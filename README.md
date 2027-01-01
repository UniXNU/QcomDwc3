# QcomDwc3

USB device and host mode for Qualcomm DWC3 controllers behind Apple's own stacks on iPadOS 27 (24A446).

`QcomDwc3Xdci` derives from the system's `AppleUSBXDCI` and `QcomDwc3Xhci` from `AppleUSBXHCI`. Each supplies what an Apple SoC subclass supplies: the register window, the interrupt, power and the PHYs. `IOUSBDeviceFamily`, `AppleUSBDeviceMux`, `IOUSBHostFamily`, configd's `USBDeviceConfiguration` plug-in and `lockdownd` run unchanged.

## Hardware

SM8550 with a PM8550B eUSB2 repeater, a QMP USB3/DP PHY and a PS5169 retimer. Sequences follow mainline Linux (`dwc3-qcom.c`, `phy-snps-eusb2.c`, `phy-qcom-eusb2-repeater.c`, `phy-qcom-qmp-combo.c`, `ps5169.c`). `QcomEusb2Phy.h` and `QcomQmpUsb3.h` are GPL-2.0-only (`LICENSE`); the rest is BSD-2-Clause-Patent (`LICENSES/BSD-2-Clause-Patent.txt`).

## Roles

UCSI reports the cable partner: a host selects device mode and a peripheral selects host mode. Until UCSI answers, the charger's online value stands in for a host. One role runs at a time, with a core soft reset between roles.

In host mode the device stack asks for no power. The xHCI subclass keeps the controller on while its ports are idle, and the role thread keeps the ports, hubs, devices and class drivers below it on.

SM8550 routes one interrupt line to interrupter 0. The subclass services interrupters 1 and 2 from a timer on the controller's work loop: every 100 us for 20 ms after a doorbell or an event, otherwise every 4 ms. This needs `isochronousFilterInterrupt`, `isochronousInterrupt`, `ioInterrupt` and `ringDoorbell` in the board's `AppleUSBXHCI` class layout (board build scripts for macOS 26C5035r validate all four fail-closed). Without `isochronousInterrupt`/`ioInterrupt`/`ringDoorbell`, secondary interrupter polling is not built; without `isochronousFilterInterrupt`, normal interrupter 1 still runs while isochronous transfers on interrupter 2 do not complete.

## Interfaces

- `qcom_dwc3_bring_up()`, `qcom_dwc3_publish()`: called by the board's USB probe.
- `qcom_dwc3_vbus(int)`: the charger's online value.
- `qcom_dwc3_usb_host_attached()`: true while an external USB host is actively enumerated on the DWC3 device controller; while true, `qcom_ucsi_request_data_host()` refuses `SET_UOR(DFP)` (`DR_Swap`) and `qcom_ucsi_data_host()` returns `-16` (`-EBUSY`).
- `qcom_ucsi_start()`, `qcom_ucsi_receive()`, `qcom_ucsi_tick()`, `qcom_ucsi_polling()`, `qcom_ucsi_request_data_host()`, `qcom_ucsi_data_host()`, `qcom_ucsi_connection()`: UCSI over the charger's GLINK channel.
- Boot argument `usb`: 1 runs the driver, 2 adds register sampling, 3 also takes the controller off the bus and back once.
- Boot arguments `usb-host=<s>` and `usb-back=<s>`: force host mode after a delay, then return to the cable's role.
- Boot argument `usb-ss=0`: USB 2 only on the same cable.
- Boot argument `usb-host-only=1`: host role from boot without the device controller, for bring-up.
- Boot argument `usb-host-quirks`: mask of host settings, default `0x0e`. `hostQuirksMask()` and `applyDwc3HostQuirks()` list the bits.
- Boot argument `usb-max-intrs1=1`: report one interrupter to the family and skip the timer. Not tested.
- `qcom_dwc3_format_diag()`: roles, controller registers, interrupter progress and the first failed transfers as text.
- `native_usb_stats`: the `[usb]` rows of the boot log (`log-sys=1`).

## Coherence

`AppleUSBXDCI` does no cache maintenance. Stream 0x40 uses its own stage 1 SMMU context with an identity map of DRAM in write-back inner shareable 1 GiB blocks. The shared bypass bank leaves this master non-coherent.

## State

| State | Features |
| --- | --- |
| Working | Enumeration as `05ac:12ab` at 10 Gbps on a USB 3 cable and 480 Mbps on a USB 2 cable, re-enumeration, Trust dialog, pairing with a Mac, lockdown sessions and service start |
| Working | Host mode on macOS 27.3: a USB 3 SSD on the port enumerates at 5 Gbps, mounts, and enumerates again after a reconnect |
| Partial | Hubs enumerate. Most devices behind a hub answer the device descriptor and then fail with transaction errors |
| Partial | Sleep with an SSD attached: bulk transfers time out for up to 30 s after the wake |
| Not tested | Sustained transfers, app installation, the reverse cable orientation on USB 3 in device mode, host mode on iPadOS |
