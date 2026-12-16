"""Cross-platform serial port discovery for TELEM2 FTDI, Pixhawk USB, and HX711 Teensy rigs."""

from typing import Any


def list_serial_ports() -> list[dict[str, Any]]:
    """Return discovered serial ports with heuristic hardware role tags for UI selectors."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []

    ports = []
    found = sorted(list_ports.comports(), key=lambda p: p.device)
    devices = {p.device for p in found}
    for port in found:
        # macOS lists each adapter as /dev/tty.* and /dev/cu.*; outgoing connections should use cu.*.
        if port.device.startswith("/dev/tty.") and port.device.replace("/dev/tty.", "/dev/cu.", 1) in devices:
            continue
        desc = f"{port.description or ''} {port.manufacturer or ''} {port.hwid or ''}".lower()
        role = "unknown"
        if "px4" in desc or "fmu" in desc or "pixhawk" in desc or "holybro" in desc or "26ac:" in desc:
            role = "pixhawk_usb"
        elif any(
            tok in desc
            for tok in ("ftdi", "cp210", "usb serial", "usb-serial", "usbserial", "ch340", "uart", "0403:", "10c4:", "1a86:", "067b:")
        ):
            role = "telem2_uart"
        elif "teensy" in desc or "16c0:" in desc or "hx711" in desc:
            role = "load_cell_teensy"
        ports.append({
            "device": port.device,
            "description": port.description or port.device,
            "manufacturer": port.manufacturer or "",
            "vid": port.vid,
            "pid": port.pid,
            "role": role,
        })
    return ports
