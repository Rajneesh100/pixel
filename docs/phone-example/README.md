# Worked example: the phone Pixel was built on

Xiaomi Redmi 4X / Redmi 4 India, codename **santoni**: Snapdragon 435 (msm8937), 8 × Cortex-A53, arm64, 2 GB RAM,
shipped with MIUI 11 (Android 7.1.2). Now: **LineageOS 23.2 for microG** (Android 16, kernel 4.19) + **Magisk 31.1**
root + Termux. These are the exact steps that worked; other Xiaomi Snapdragon phones go much the same way.

Every file used is in [download.ps1](download.ps1) (Windows PowerShell; ~3.3 GB with the stock restore image,
`-SkipStock` without it), with its SHA-256 or MD5 checked: the LineageOS build, Magisk, Termux, Termux:Widget, the Mi
Unlock tool, Tailscale for arm64, and the stock MIUI image. You also need Android's platform tools (`adb`, `fastboot`).

## 1. Unlock the bootloader

1. Keep the SIM in and stay signed into the Mi account on the phone. Do not factory-reset.
2. `adb reboot bootloader` (or power off, hold **Vol Down + Power**).
3. Run the Mi Unlock tool, sign in with the **same** Mi account, press **Unlock**.
4. It says either "unlocked" or "try again after N hours". If it asks you to wait, wait, without re-linking the
   account on the phone in the meantime. (On this phone no wait was needed.)

Unlocking erases the phone. Turn *Developer options → USB debugging* back on afterwards.

## 2. Install LineageOS (wipes the phone)

```
adb reboot bootloader
fastboot devices                                          # must list the phone
fastboot flash recovery lineage-23.2-20260812-microG-Mi8937-recovery.img
fastboot boot lineage-23.2-20260812-microG-Mi8937-recovery.img
```

In Lineage Recovery (it must show the LineageOS logo):

1. **Factory reset → Format data / factory reset**.
2. Back → **Apply update → Apply from ADB**, then on the computer:
   `adb -d sideload lineage-23.2-20260812-microG-Mi8937.zip`
   (stopping at 47 % with "failed to read command: Success" is normal).
3. **Reboot system now**. The first boot can take up to 15 minutes.

The official guide for the device: https://wiki.lineageos.org/devices/Mi8937/install

## 3. Root

1. Install `Magisk-v31.1.apk`. In the app, patch `lineage-23.2-20260812-microG-Mi8937-boot.img`.
2. `fastboot flash boot <the patched image>`, reboot.
3. Magisk → Superuser → **+**: allow *Shell* (for adb) and *Termux*. Magisk 31 never prompts for adb root, so add
   *Shell* by hand. Test: `adb shell su -c id` must print `uid=0(root)`.

## 4. Then the common steps

Termux, ssh, Tailscale and the phone programs, as in [5-phone.md](../5-phone.md). On this phone Tailscale runs
headless and on demand ([phone/setup/tailscale-setup.sh](../../phone/setup/tailscale-setup.sh)): it uses about 35 MB of
RAM while on and nothing while off, which matters with 2 GB.

## Quirks of this phone

- Touch near the screen's edge is unreliable (the "0" key on the keyboard does not register). Type through
  `adb shell input text ...` when needed.
- The first `ssh` after the phone has been idle can time out (Wi-Fi power saving): run it again.
- Keep it on a charger while it is the robot's head.
- Use a "High Endurance" SD card if you log to one; an old card here failed read-back tests and was replaced.

## Getting back to stock MIUI

If fastboot still works (Vol Down + Power shows the Mi bunny) and the bootloader is unlocked: unpack the stock image
from `download.ps1` and run its `flash_all.bat`. **Never run `flash_all_lock.bat`** while experimenting: relocking
the bootloader on anything not 100 % stock can hard-brick the phone.

If fastboot itself is dead (black screen, the computer shows "Qualcomm HS-USB QDLoader 9008"), the phone is in EDL
mode. The stock image contains the EDL files (`prog_emmc_firehose_8937_ddr.mbn`, `rawprogram0.xml`, `patch0.xml`);
flash it with Xiaomi MiFlash ("clean all"). Getting into EDL on this phone may need the test-point method.
