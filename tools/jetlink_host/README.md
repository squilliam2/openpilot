# Jetlink laptop setup for StarPilot

Setup for the laptop that runs the big model for the comma over USB
(Jetlink). Run it once on the laptop, offroad. It does four things:

| | What it fixes | How |
| --- | --- | --- |
| Lid closed | The laptop slept with the lid closed; the comma lost the big model for 16 minutes on route 38 | Holds the laptop awake while the comma is plugged in, and for 15 minutes after it leaves |
| Late frames | Frames came back late when other apps were busy ("runs fine if nothing else is running") | Runs `jetlink-server`'s threads with real-time scheduling while it serves, so no other app can delay a frame |
| Latency | About 30 ms of model time on every frame | Split TensorRT plans: the vision part of the model starts as soon as the comma has sent the image (Jetlink 0.11's early warp, now on in StarPilot) |
| CPU wake-up | Cores ramping up for every frame | CPU energy preference set to `performance` while the server runs, put back when it stops; your power limit (for example 45 W) is unchanged |

On routes 32 and 38 the late frames were neither the 45 W limit nor the comma: the
GPU's own time stayed about 30 ms whether frames were late or not, and the comma
sent them on time. The time went between the comma's send and the reply, on the
laptop around the GPU or its USB link, most likely other programs on the laptop's
CPU (the comma's logs cannot show the laptop's CPU).

## Linux (Ubuntu and other systemd distributions)

From a clone of this branch on the laptop:

```bash
sudo tools/jetlink_host/linux/install.sh --resplit
```

`--resplit` prepares your downloaded models again as split plans, a few
minutes each. Leave it off to do that later with
`sudo tools/jetlink_host/linux/resplit.sh`. Models prepared from now on are
split automatically. `resplit.sh --whole` undoes it. A model whose build
fails, or is stopped, keeps the engine it had, and the server starts again
either way.

To check:

```bash
systemd-inhibit --list
```

While the comma is plugged in, the list shows **Jetlink (StarPilot)**
blocking `sleep:idle:handle-lid-switch`.

```bash
chrt -p "$(systemctl show -p MainPID --value jetlink-server)"
```

This shows `SCHED_RR` priority 20. While the server builds or loads an
engine it shows `SCHED_OTHER`: a build is minutes of full CPU inside the
server, and at real-time priority it would freeze the desktop and starve the
kernel's own threads. No frames are served then, so nothing is lost; the
switch each way comes within a second. `journalctl -u jetlink-host-perf`
shows each switch, or that the kernel refused real-time scheduling.

Measure the difference on your own laptop. With the comma unplugged and the car
off, run:

```bash
sudo tools/jetlink_host/linux/bench.sh
```

It times the model three ways:
- idle laptop;
- busy laptop with normal scheduling (what route 38 saw);
- busy laptop with the new scheduling.

Compare p99 and max. A frame has 50 ms, and the comma holds one that isn't
back within 46 ms.

Settings are in `/etc/jetlink/starpilot-host.env`:

- **Grace period:** how long to stay awake after the comma leaves.
- **Power profile (optional):** raises the laptop's power limits.
- **GPU clock lock (optional):** keeps the GPU from slowing down between frames.
- **CPU idle cap (optional):** keeps the CPUs out of deep idle states.

The power profile, GPU clock lock and CPU idle cap are off by default. They
use more power, so try them with `bench.sh`.

Remove everything:

```bash
sudo tools/jetlink_host/linux/install.sh --uninstall
```

## Windows with WSL2

If Jetlink runs inside WSL2, Windows decides when the laptop sleeps.
`usbipd-win` carries the comma's USB into WSL. Each time the comma reconnects
it shows up as a new device, and usbipd does not attach it to WSL by itself.
So the comma can stay on the small model until you replug it.

1. In WSL, run the Linux steps above. That sets up real-time scheduling and
   split plans; the Linux keep-awake is skipped in WSL.
2. In Windows, open PowerShell as administrator in `tools\jetlink_host\windows`
   and run:

   ```powershell
   powershell -ExecutionPolicy Bypass -File .\jetlink-keepawake.ps1 -Install
   ```

It installs a task that starts when you sign in. While the comma is plugged in
(and for 15 minutes after):

- closing the lid does nothing;
- USB selective suspend is off;
- Windows does not sleep when idle;
- the comma is attached to WSL again whenever it reconnects;
- WSL keeps running, so `jetlink-server` keeps running.

After that, your power settings go back to what they were. The log is in
`%LOCALAPPDATA%\StarPilot\jetlink-keepawake.log`, with any usbipd or
powercfg error; the task keeps watching after one. To remove it, run the
same command with `-Uninstall`.

Also on Windows:

- Plug the laptop in and set **Settings > System > Power > Power mode** to
  **Best performance**.
- Turn on **Hardware-accelerated GPU scheduling** under **Settings > System >
  Display > Graphics**.

## Both

- **Keep the display off the NVIDIA GPU.** Hybrid laptops can run the display on either
  GPU. Use **Hybrid/Optimus** mode so the screen is drawn by the integrated GPU
  and the NVIDIA GPU only runs the model.
