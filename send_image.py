#!/usr/bin/env python3
"""Select a photo, convert it to QVGA JPEG, and send it to the LoRa sender ESP32."""
import argparse
import binascii
import io
import struct
import sys
import time
from pathlib import Path

from PIL import Image, ImageOps
import serial
from serial.tools import list_ports

MAX_BYTES = 8192


def choose_file() -> Path:
    import tkinter as tk
    from tkinter import filedialog

    root = tk.Tk()
    root.withdraw()
    filename = filedialog.askopenfilename(
        title="送信する画像を選択",
        filetypes=[("画像", "*.jpg *.jpeg *.png *.webp *.bmp"), ("すべて", "*.*")],
    )
    root.destroy()
    if not filename:
        raise SystemExit("画像が選択されませんでした。")
    return Path(filename)


def convert_to_jpeg(path: Path, quality: int) -> bytes:
    with Image.open(path) as image:
        # 中央トリミングで必ず320x240へ統一する。
        qvga = ImageOps.fit(image.convert("RGB"), (320, 240), method=Image.Resampling.LANCZOS)
        output = io.BytesIO()
        qvga.save(output, format="JPEG", quality=quality, optimize=True)
        return output.getvalue()


def choose_port() -> str:
    ports = list(list_ports.comports())
    if not ports:
        raise SystemExit("ESP32のシリアルポートが見つかりません。")
    print("利用可能なポート:")
    for index, port in enumerate(ports, start=1):
        print(f"  {index}: {port.device}  {port.description}")
    answer = input("送信側ESP32の番号: ").strip()
    try:
        return ports[int(answer) - 1].device
    except (ValueError, IndexError):
        raise SystemExit("番号が正しくありません。")


def main() -> None:
    parser = argparse.ArgumentParser(description="QVGA JPEGを送信側ESP32へ投入します")
    parser.add_argument("--port", help="送信側ESP32のポート。例: /dev/cu.usbserial-110")
    parser.add_argument("--file", type=Path, help="画像ファイル。省略時は選択画面を開きます")
    parser.add_argument("--quality", type=int, default=5, choices=range(1, 96), metavar="1-95")
    args = parser.parse_args()

    image_path = args.file or choose_file()
    jpeg = image_path.read_bytes()
    if len(jpeg) > MAX_BYTES:
        raise SystemExit(
            f"JPEGが{len(jpeg)} byteです。上限は{MAX_BYTES} byteです。"
            " --qualityを下げるか、より小さい画像を選んでください。"
        )

    port = args.port or choose_port()
    crc = binascii.crc32(jpeg) & 0xFFFFFFFF
    packet = b"JP" + struct.pack(">II", len(jpeg), crc) + jpeg
    print(f"送信画像: {image_path.name}")
    print(f"QVGA JPEG: {len(jpeg)} byte / quality={args.quality} / CRC32={crc:08X}")

    # シリアルポートを開くとESP32が再起動することがあるため、起動待ちを入れる。
    with serial.Serial(port, 115200, timeout=0.25) as device:
        time.sleep(2)
        device.reset_input_buffer()
        device.write(packet)
        device.flush()
        print("ESP32へ投入しました。LoRa転送完了を待っています...")

        deadline = time.monotonic() + 900
        while time.monotonic() < deadline:
            message = device.readline().decode(
                "utf-8",
                errors="replace"
            ).strip()

            if not message:
                continue

            print(message)

            if message in ("complete", "Transfer complete"):
                print("完了: 受信側が画像復元を確認しました。Google Drive側の保存結果を確認してください。")
                return

            if message in ("failed", "Transfer failed"):
                print("失敗: 送信側が転送失敗を報告しました。")
                return

        print("タイムアウト: 送信側の応答がありません。")


if __name__ == "__main__":
    main()
