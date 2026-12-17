# RFID LAN Typer (Windows)

Types the Pi's code list into the focused window over LAN (no Bluetooth).
Endpoints used: `POST /api/lan/send`, `GET /api/lan/pending`, `POST /api/lan/done`.

Build (any OS, zig from `pip install ziglang`):

    python3 -m ziglang cc -target x86_64-windows-gnu -O2 -municode -Wl,--subsystem,windows \
      -o RFID-LAN-Typer.exe rfid_lan_typer.c -lwinhttp -luser32 -lgdi32
