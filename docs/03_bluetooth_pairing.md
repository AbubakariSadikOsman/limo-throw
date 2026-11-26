# 03. Bluetooth pairing

Goal: your laptop gets a serial port (`/dev/rfcomm0`) wired to the arm over
Bluetooth, so pymycobot works exactly as it would over USB.

## Step 0: Check that your arm supports Bluetooth

The myCobot 280 M5 has Bluetooth hardware, but it is only usable with Bluetooth
firmware on the controller. Elephant Robotics publishes a separate Bluetooth
firmware (used with their phone controller app) next to the USB "Transponder"
firmware, and the two are not always loaded at the same time.

Check in **myStudio** (Elephant Robotics' flasher/tool): which firmware is
installed on the Basic (M5) and the Atom, and whether a Bluetooth option is
shown. If Bluetooth is not available on your firmware, either flash the
Bluetooth firmware per Elephant Robotics' documentation, or use USB for now
(`--port /dev/ttyUSB0` everywhere): all the code in this project is the same.

Note: the LIMO Cobot normally has the arm wired to the LIMO's computer. This
guide connects your laptop to the arm directly. Make sure nothing else (LIMO
software, myStudio, a phone app) is connected to the arm at the same time.

## Step 1: Put the arm in Bluetooth mode

Power the arm on and select Bluetooth/the Bluetooth app on the M5 screen (menu
names depend on firmware). The arm should now be discoverable.

## Step 2: Pair from Linux

```bash
bluetoothctl
[bluetooth]# power on
[bluetooth]# agent on
[bluetooth]# scan on
```

Wait until a device with a name like `MyCobot...` or `M5...` appears; note its
MAC (`AA:BB:CC:DD:EE:FF`). Then:

```bash
[bluetooth]# scan off
[bluetooth]# pair AA:BB:CC:DD:EE:FF
[bluetooth]# trust AA:BB:CC:DD:EE:FF
[bluetooth]# quit
```

If it asks for a PIN, try `1234` or `0000`.

## Step 3: Create the serial port

```bash
sudo rfcomm bind 0 AA:BB:CC:DD:EE:FF 1
ls -l /dev/rfcomm0
```

Or do steps 2 and 3 together:

```bash
bash scripts/bluetooth_bind.sh AA:BB:CC:DD:EE:FF
```

The last argument is the RFCOMM channel (default 1). If the connection is
refused, find the channel with `sdptool browse AA:BB:CC:DD:EE:FF` and look for
"Serial Port" (`Channel:`).

## Step 4: Permissions

```bash
groups | grep dialout     # you must be in dialout (log out/in after setup script)
```

## Step 5: Verify

```bash
python3 scripts/test_connection.py --port /dev/rfcomm0
```

Continue with [04_connection_test.md](04_connection_test.md).

## Things to know about Bluetooth for this project

- Latency and jitter are higher than USB and vary. It is fine for sending a pose and polling joint angles at about 10 Hz. It is NOT suitable for streaming a throw in real time.
- Because of that, the driver sends the throw as ONE command (`throw_macro`) and then schedules the gripper release locally on the laptop. Measure the release delay (docs/11) and expect some run-to-run spread.
- If release timing spread is your main error source, switch to USB for the throwing runs (change only `port:` in `params.yaml`).
- `rfcomm` is deprecated but still works on Ubuntu 22.04.
- To make the binding survive reboot, re-run `bluetooth_bind.sh` (simplest) after each boot.

Next: [04_connection_test.md](04_connection_test.md)
