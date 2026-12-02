"""Write manifest.json for a release: which file flashes which board, and how.

The Airframes apps and Airwaves OS read this to pick, verify and flash the
right file. Usage: python3 scripts/manifest.py <version> <dist dir>
"""
import hashlib
import json
import pathlib
import sys

BOARDS = {
    "t3s3": {
        "name": "LilyGO T3-S3 SX1262",
        "chip": "esp32s3",
        "usb": ["303a:1001", "10c4:ea60", "1a86:55d4"],
        "method": "esptool",
        "offset": 0,
        "wifi": True,
        "ble": False,
    },
    "heltec_v3": {
        "name": "Heltec WiFi LoRa 32 V3",
        "chip": "esp32s3",
        "usb": ["10c4:ea60"],
        "method": "esptool",
        "offset": 0,
        "wifi": True,
        "ble": False,
    },
    "techo": {
        "name": "LilyGO T-Echo",
        "chip": "nrf52840",
        "usb": ["239a:8029", "239a:0029"],
        "method": "uf2",
        "uf2_board_id": "TEcho-v1",
        "softdevice": "S140 6.1.1",
        "wifi": False,
        "ble": True,
    },
}


def sha256(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    version, dist = sys.argv[1], pathlib.Path(sys.argv[2])
    boards = []
    for board, info in BOARDS.items():
        suffix = ".uf2" if info["method"] == "uf2" else ".bin"
        path = dist / f"{board}-{version}{suffix}"
        if not path.exists():
            continue
        boards.append({
            "id": board,
            **info,
            "file": path.name,
            "size": path.stat().st_size,
            "sha256": sha256(path),
        })
    json.dump({"version": version, "format": 1, "boards": boards}, sys.stdout, indent=2)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
