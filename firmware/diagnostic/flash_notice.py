"""Ask the booted controller to show the LCD warning before a USB upload."""

from time import monotonic

import serial

Import("env")


def warn_before_upload(target, source, env):
    if env.subst("$UPLOAD_PROTOCOL") != "esptool":
        return 0
    env.AutodetectUploadPort()
    port_name = env.subst("$UPLOAD_PORT")
    baud = int(env.GetProjectOption("monitor_speed", "115200"))
    framing = env.GetProjectOption("custom_flash_notice_framing", "8N1")
    if framing not in ("8N1", "8E1", "8O1", "8N2"):
        print("Invalid custom_flash_notice_framing; expected 8N1, 8E1, 8O1 or 8N2.")
        return 1
    try:
        port = serial.Serial(
            baudrate=baud, bytesize=8, parity=framing[1], stopbits=int(framing[2]),
            timeout=0.1, write_timeout=0.5,
        )
        port.port = port_name
        port.dtr = port.rts = False
        with port:
            port.write(b"\nFLASH PREPARE\n")
            deadline = monotonic() + 1.5
            line = b""
            while monotonic() < deadline:
                chunk = port.read_until(b"\n", size=256)
                line += chunk
                if not chunk.endswith(b"\n"):
                    continue
                reply = line.strip()
                line = b""
                if reply == b"FLASH BUSY":
                    print("USB upload refused: an acquisition or heat trial is active.")
                    return 1
                if reply == b"FLASH READY":
                    print("The controller displayed the flash warning.")
                    return 0
                if reply == b"FLASH NO LCD":
                    print("The controller stopped heating but could not display the flash warning.")
                    return 0
    except (OSError, serial.SerialException) as error:
        print(f"Could not prepare USB upload on {port_name}: {error}")
        return 1

    print("No flash warning acknowledgement. Continuing for compatibility with older firmware.")
    return 0


env.AddPreAction("upload", warn_before_upload)
