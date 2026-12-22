#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""OTA-хост для elephant-air-quality (ESP32) по алгоритму Rev3.

Пушит app-образ (например, release/ble-esp32-app-v1.0.11.bin) в слот B
прибора через UART (COM-порт) или BLE NUS — код протокола одинаковый.

Каналы:
  python tools/ota_host.py --port COM13  release\\ble-esp32-app-v1.0.11.bin
  python tools/ota_host.py --ble AA:BB:CC:DD:EE:FF release\\ble-esp32-app-v1.0.11.bin

Опции: --chunk N (по умолчанию 96; по UART можно больше, напр. 256),
       --baud 115200, --timeout 10.

Зависимости: pyserial (--port), bleak (--ble):  pip install pyserial bleak

Протокол (текстовое MVP, payload в HEX):
  OTA_GETINFO
  OTA_START <total_len> <crc32hex>
  OTA_DATA <offset> <len> <crc16hex> <hex>   → OK next_offset=… / NACK <code> …
  OTA_VERIFY / OTA_INSTALL / OTA_ABORT / OTA_STATUS
CRC32 — zlib-совместимый; CRC16 — CCITT-FALSE (poly 0x1021, init 0xFFFF).
"""
import argparse
import sys
import time
import zlib

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class OtaError(Exception):
    pass


# ─── Каналы ───────────────────────────────────────────────────────────────────

class SerialChannel:
    def __init__(self, port: str, baud: int):
        from serial import Serial  # pyserial
        self.ser = Serial(port, baud, timeout=2)

    def send(self, line: str):
        self.ser.reset_input_buffer()
        self.ser.write((line + "\n").encode("ascii"))

    def read_line(self, timeout: float) -> str:
        deadline = time.time() + timeout
        buf = b""
        while time.time() < deadline:
            chunk = self.ser.read(64)
            if chunk:
                buf += chunk
                if b"\n" in buf:
                    text = buf.decode("utf-8", "replace")
                    return text.split("\n")[0].strip()
        raise OtaError("timeout waiting for response")

    def close(self):
        self.ser.close()


class BleChannel:
    """BLE NUS: RX 6E400002 (write без ответа), TX 6E400003 (notify)."""

    RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
    TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

    def __init__(self, address: str):
        import asyncio
        from bleak import BleakClient
        self.asyncio = asyncio
        self.BleakClient = BleakClient
        self.address = address
        self.client = None
        self._buf = b""
        self._event = None
        self._loop = None
        self._run_sync(self._connect)

    async def _connect(self):
        self.client = self.BleakClient(self.address)
        await self.client.connect()
        await self.client.start_notify(self.TX_UUID, self._on_notify)

    def _on_notify(self, _handle, data: bytearray):
        self._buf += bytes(data)

    # Синхронная обёртка над asyncio (скрипт консольный).
    def _run_sync(self, coro):
        loop = self.asyncio.new_event_loop()
        self._loop = loop
        try:
            loop.run_until_complete(coro)
        finally:
            pass

    def _await(self, coro):
        return self._loop.run_until_complete(coro)

    def send(self, line: str):
        payload = (line + "\n").encode("ascii")
        mtu = getattr(self.client, "mtu_size", 247)
        if len(payload) > mtu - 3:
            raise OtaError(f"BLE MTU {mtu} мал для строки {len(payload)} байт — уменьшите --chunk")
        self._buf = b""
        self._await(self.client.write_gatt_char(self.RX_UUID, payload, response=False))

    def read_line(self, timeout: float) -> str:
        # Прибор отвечает одним notify без терминатора: ждём любые данные.
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._buf:
                self._await(self.asyncio.sleep(0.05))  # дособрать, если пришло кусками
                return self._buf.decode("utf-8", "replace").strip()
            self._await(self.asyncio.sleep(0.05))
        raise OtaError("timeout waiting for response")

    def close(self):
        try:
            self._await(self.client.disconnect())
        except Exception:
            pass
        if self._loop:
            self._loop.close()


# ─── Протокол ─────────────────────────────────────────────────────────────────

class OtaHost:
    def __init__(self, channel, timeout: float):
        self.ch = channel
        self.timeout = timeout

    def command(self, line: str, retries: int = 3) -> str:
        """Отправить команду, дождаться ответа (Rev3 §5: ретрай ×3, таймаут)."""
        last_err = None
        for attempt in range(1, retries + 1):
            try:
                self.ch.send(line)
                resp = self.ch.read_line(self.timeout)
                if resp:
                    return resp
                last_err = OtaError("empty response")
            except OtaError as e:
                last_err = e
                print(f"  ! попытка {attempt}/{retries} не удалась: {e}")
                time.sleep(1)
        raise OtaError(f"нет ответа на \"{line[:40]}…\": {last_err}")

    @staticmethod
    def require_ok(resp: str, what: str) -> str:
        if not resp.startswith("OK"):
            raise OtaError(f"{what}: {resp}")
        return resp

    def get_info(self) -> dict:
        resp = self.command("OTA_GETINFO")
        fields = {}
        for token in resp.replace("OTA:", "").split():
            if "=" in token:
                k, v = token.split("=", 1)
                fields[k] = v
        return fields

    def transfer(self, fw: bytes, chunk_size: int):
        total = len(fw)
        crc32 = zlib.crc32(fw) & 0xFFFFFFFF
        resp = self.command(f"OTA_START {total} {crc32:08x}")
        self.require_ok(resp, "OTA_START")
        print(f"  START: {resp}")

        offset = 0
        n_chunks = (total + chunk_size - 1) // chunk_size
        started = time.time()
        while offset < total:
            chunk = fw[offset:offset + chunk_size]
            line = f"OTA_DATA {offset} {len(chunk)} {crc16_ccitt(chunk):04x} {chunk.hex().upper()}"
            resp = self.command(line)
            if not resp.startswith("OK"):
                # Rev3 §5: DUPLICATE/OUT_OF_ORDER → слать с expected_offset.
                if "expected_offset=" in resp:
                    expected = int(resp.split("expected_offset=")[1].split()[0])
                    if expected != offset:
                        offset = expected
                        continue
                raise OtaError(f"OTA_DATA @{offset}: {resp}")
            offset += len(chunk)
            done = (offset * 100) // total
            rate = offset / max(time.time() - started, 0.001) / 1024
            print(f"\r  [{done:3d}%] {offset}/{total} ({rate:.1f} КБ/с)", end="", flush=True)
        print()

    def update(self, fw: bytes, chunk_size: int):
        print("1/5 Прибор:")
        info = self.get_info()
        print("  " + " ".join(f"{k}={v}" for k, v in info.items()))
        if info.get("state", "IDLE") not in ("IDLE", "ERROR"):
            print("  сессия активна — OTA_ABORT")
            self.command("OTA_ABORT")

        print("2/5 Передача образа:")
        self.transfer(fw, chunk_size)

        print("3/5 VERIFY (CRC32 по чтению из слота B):")
        self.require_ok(self.command("OTA_VERIFY"), "OTA_VERIFY")

        print("4/5 INSTALL (переключение слота + ребут):")
        self.require_ok(self.command("OTA_INSTALL"), "OTA_INSTALL")
        time.sleep(5)  # ребут + поднятие стека

        print("5/5 Проверка после ребута:")
        info = self.get_info()
        print("  " + " ".join(f"{k}={v}" for k, v in info.items()))
        if info.get("last_install") == "OK":
            print("Готово: новая прошивка в работе (last_install=OK).")
        else:
            print("Внимание: last_install != OK — проверьте OTA_GETINFO/логи.")


def main():
    ap = argparse.ArgumentParser(description="OTA-хост Rev3 для elephant-air-quality")
    ap.add_argument("firmware", help="app-образ .bin (release/ble-esp32-app-v*.bin)")
    ap.add_argument("--port", help="COM-порт, напр. COM13")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--ble", help="BLE MAC-адрес прибора (NUS)")
    ap.add_argument("--chunk", type=int, default=96,
                    help="размер чанка, байт (по UART можно 256)")
    ap.add_argument("--timeout", type=float, default=10.0, help="таймаут ответа, с")
    args = ap.parse_args()

    if not args.port and not args.ble:
        ap.error("укажите --port COM13 или --ble <MAC>")

    with open(args.firmware, "rb") as f:
        fw = f.read()
    print(f"образ: {args.firmware} ({len(fw)} байт, crc32={zlib.crc32(fw) & 0xFFFFFFFF:08x})")

    channel = None
    try:
        if args.port:
            print(f"канал: UART {args.port} @ {args.baud}")
            channel = SerialChannel(args.port, args.baud)
        else:
            print(f"канал: BLE NUS {args.ble}")
            channel = BleChannel(args.ble)
        OtaHost(channel, args.timeout).update(fw, args.chunk)
    except OtaError as e:
        print(f"\nОШИБКА: {e}")
        if channel:
            try:
                channel.send("OTA_ABORT")
            except Exception:
                pass
        sys.exit(1)
    finally:
        if channel:
            channel.close()


if __name__ == "__main__":
    main()
