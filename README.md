# Rift S on Linux

**Rift S, liberated.** The Oculus/Meta Rift S, fully working on Linux SteamVR: in-headset Room Setup and boundary, headset and controller tracking, haptics, a Settings app and an in-headset desktop. No Oculus software, no Windows, no Meta account.

Free and open source, built on Monado and Basalt. Steam and SteamVR are installed separately.

## Demo

[![Rift S on Linux: SteamVR dashboard, passthrough and the in-headset desktop](https://files.lbgos.dev/f/5d3660e46bee46740f70527368118dad/rift-s-linux-demo-74b99cc1.gif)](https://files.lbgos.dev/f/3a0ac9436abd84141d30bb87d0158c55/rift-s-linux-demo-take2-clean-5f638529.mp4)

[Full-quality video (19 s, MP4)](https://files.lbgos.dev/f/3a0ac9436abd84141d30bb87d0158c55/rift-s-linux-demo-take2-clean-5f638529.mp4), recorded from SteamVR's VR View on the test machine.

## Features

- In-headset Room Setup with floor calibration, a persistent boundary and saved-room recognition.
- A stable dashboard and a held position with IMU rotation when headset tracking is lost.
- Headset and both Touch controller tracking, with controller haptics.
- Rift S Settings for device state, controller pairing, software IPD, recentering and Room Setup, with an 80 fps zero-copy headset preview and fullscreen. The preview drops to 1 fps in standby.
- An in-headset Desktop overlay with mouse, scrolling and keyboard input on KDE Plasma Wayland.

## Requirements

- Oculus Rift S, its Touch controllers, USB 3 and DisplayPort.
- An x86-64 Linux desktop with a systemd user session and local USB seat access.
- Native Steam with SteamVR installed from the Steam library. Flatpak and Snap Steam are not supported: Valve does not support SteamVR in them because they break DRM leasing and asynchronous reprojection.
- A Vulkan-capable GPU and drivers supported by SteamVR's direct display mode. Current testing uses an NVIDIA RTX 3090.
- The patched Basalt build. The Arch packages include it; an unpatched Basalt lacks the required reconnect support.
- KDE Plasma Wayland for the Desktop overlay.

## Install

Close SteamVR and Settings before installing or upgrading.

On Arch Linux and derivatives, install the prebuilt package from the [latest release](https://github.com/lbgos/rift-s-linux/releases/latest):

```sh
curl -LO https://github.com/lbgos/rift-s-linux/releases/latest/download/rift-s-linux-bin-x86_64.pkg.tar.zst
sudo pacman -U rift-s-linux-bin-x86_64.pkg.tar.zst
```

To build the latest `main` instead, run `makepkg -si` in [packaging/aur/basalt-monado-rifts](packaging/aur/basalt-monado-rifts), then in [packaging/aur/rift-s-linux-git](packaging/aur/rift-s-linux-git). AUR submission is pending.

On other distributions, install the universal build into your home directory. It needs no SteamVR launch option; the udev rule asks for your password once. Settings needs glibc 2.35 or newer and WebKitGTK 4.1 (Debian/Ubuntu `libwebkit2gtk-4.1-0`, Fedora `webkit2gtk4.1`).

```sh
curl -LO https://github.com/lbgos/rift-s-linux/releases/latest/download/rift-s-linux-x86_64.tar.xz
dir=$(mktemp -d)
tar -xf rift-s-linux-x86_64.tar.xz -C "$dir" --strip-components=1
"$dir/install.sh"
```

`install.sh --uninstall` removes it. Remove the universal build before installing a system package, and the reverse. [packaging/universal](packaging/universal) describes how it is built; [packaging/release/build.sh](packaging/release/build.sh) builds every release asset.

To update from r32 on, close SteamVR and run `rifts-setup update`, or `~/.local/share/rift-s-linux/bin/rifts-setup update` for the universal build. It installs the latest release for your install type after checking its SHA-256; `--check` only reports whether one is available. Older releases update with the commands above.

## Build from source

Install a C/C++ toolchain, CMake, Ninja, Eigen, TBB, fmt, OpenCV, Vulkan headers and loader, glslang, libusb, SDL2, cJSON, libcap, systemd and the X11, Wayland and DRM development libraries. The Desktop overlay also needs PipeWire development files, wayland-scanner, wayland-protocols and plasma-wayland-protocols. Settings needs Rust/Cargo, Node.js, pnpm, GTK3, WebKitGTK 4.1, shaderc's `glslc` and desktop-file-utils.

Build Basalt at the supported revision, applying all patches in order:

```sh
git clone https://github.com/lbgos/rift-s-linux.git
git clone https://gitlab.freedesktop.org/mateosss/basalt.git
cd basalt
git checkout df6e970c8da7636eb401a09e3317fbeaaf829b9a
git submodule update --init --recursive
for patchfile in ../rift-s-linux/patches/basalt/*.patch; do
  patch -p1 < "$patchfile"
done
cmake -S . -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
  -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_TESTS=OFF -DBUILD_TESTING=OFF \
  -DBASALT_INSTANTIATIONS_DOUBLE=OFF -DBASALT_BUILTIN_EIGEN=OFF \
  -DEIGEN_ROOT=/usr/include/eigen3 -DBASALT_BUILD_SHARED_LIBRARY_ONLY=ON \
  -DBASALT_ENABLE_ROSBAG2=OFF -DBASALT_BUILD_VISUALIZATION=OFF \
  -DCXX_MARCH=x86-64 -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build build --parallel 1
sudo cmake --install build
cd ../rift-s-linux
```

Build and install the driver in Bash:

```sh
driver_options=()
while read -r option; do driver_options+=("-D${option}=OFF"); done < <(
  sed -n 's/.*(\(XRT_BUILD_DRIVER_[A-Z0-9_]*\) .*/\1/p' CMakeLists.txt)
cmake -S . -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
  -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_TESTING=ON -DXRT_BUILD_SAMPLES=OFF \
  "${driver_options[@]}" -DXRT_BUILD_DRIVER_RIFT_S=ON -DXRT_BUILD_DRIVER_SIMULATED=ON \
  -DXRT_FEATURE_STEAMVR_PLUGIN=ON -DXRT_FEATURE_SLAM=ON \
  -DXRT_HAVE_SYSTEM_CJSON=ON -DXRT_HAVE_GST=OFF -DXRT_HAVE_BLUETOOTH=OFF \
  -DXRT_HAVE_DBUS=OFF -DXRT_HAVE_HIDAPI=OFF -DXRT_HAVE_JPEG=OFF -DXRT_HAVE_LIBBSD=OFF \
  -DXRT_HAVE_LIBUVC=OFF -DXRT_HAVE_OPENVR=OFF -DXRT_MODULE_MERCURY_HANDTRACKING=OFF
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
sudo cmake --install build
sudo tee /etc/udev/rules.d/70-monado-rifts.rules >/dev/null <<'EOF'
SUBSYSTEM=="usb", ATTRS{idVendor}=="2833", TAG+="uaccess"
KERNEL=="hidraw*", ATTRS{idVendor}=="2833", TAG+="uaccess"
EOF
sudo udevadm control --reload-rules
```

The install registers the SteamVR driver automatically through a systemd user service, including when SteamVR is installed later or in another library. The same service sets SteamVR's launch option to `vrmonitor.sh %command%`, because Steam otherwise starts SteamVR in the Steam Linux Runtime container, where the driver is not visible. Prefixed options that still end in that command (for example `QT_QPA_PLATFORM=xcb …/vrmonitor.sh %command%`) are left alone; other custom options are left alone and the service logs the command to add. It also installs the Room Setup layer, session guard and Desktop overlay. Check that CMake enables `rifts-desktop`; it skips the overlay if its dependencies are missing. SteamVR loads the driver in-process, so no separate `monado-service` needs to run.

System installs enable the service for every user from `/usr/lib/systemd/user`, so `systemctl --user disable` leaves it running. Turn it off with `systemctl --user mask --now rifts-steamvr-registration.service`. The driver stays registered; run `rifts-setup` once by hand after reinstalling SteamVR or moving its library.

Build and install Settings:

```sh
cd settings-app
pnpm install --frozen-lockfile
pnpm tauri build --no-bundle -- --locked
./install.sh
```

## First run

1. Connect USB and DisplayPort. Reconnect the headset after installation to apply USB access rules.
2. Open Steam and click SteamVR in the library. If Steam was running during the install, restart Steam once first.
3. Put on the headset and complete Room Setup. Set the floor and draw the boundary for your physical play area.
4. Set SteamVR as the OpenXR runtime once, or OpenXR games stay in a flat window on the monitor: SteamVR Settings > OpenXR > Set SteamVR as OpenXR Runtime. If that menu does not open, link the manifest (adjust the SteamVR path if your library lives elsewhere):

   ```sh
   mkdir -p ~/.config/openxr/1 && ln -sf ~/.local/share/Steam/steamapps/common/SteamVR/steamxr_linux64.json ~/.config/openxr/1/active_runtime.json
   ```

5. On later starts, look around the saved room to recognize it. Check the floor and boundary before playing.
6. Open Rift S Settings from the desktop launcher. For the full-resolution preview, enable its next-start preference and relaunch SteamVR once. On KDE, the native VR View opens minimized to supply the preview.
7. Open the dashboard's Desktop tab to use the KDE desktop inside the headset.

To pair a new or replacement Touch controller, close SteamVR and use Pair controller in Settings. Hold Menu + Y (left) or Oculus + B (right) until the controller light flashes, then select it.

## Troubleshooting

Run `rifts-setup triage`, or `~/.local/share/rift-s-linux/bin/rifts-setup triage` for the universal build. It writes machine facts to `~/.local/state/monado-rifts/triage/` and starts your coding agent (Claude Code, Codex, Gemini CLI or opencode; `--agent <command>` picks another) with the [triage playbook](.github/triage/PLAYBOOK.md). The agent asks what went wrong, reads the logs, looks for an existing fix and drafts an issue only with your approval.

On some Wayland sessions SteamVR's Qt UI starts only on XWayland. In SteamVR's Properties > General > Launch Options, put `QT_QPA_PLATFORM=xcb ` in front of the option the service set, keeping its full path:

```
QT_QPA_PLATFORM=xcb /home/<you>/.local/share/Steam/steamapps/common/SteamVR/bin/vrmonitor.sh %command%
```

The registration service keeps that prefix.

With two GPUs, connect the Rift S to the GPU your desktop renders on and pin SteamVR to it. Without the pin SteamVR can render on the other GPU and fail with `CannotDRMLeaseDisplay`. Find the vendor and device IDs with `lspci -nn | grep -Ei 'vga|3d'` (for example `[10de:2486]`) and put them in front of the launch option the same way:

```
MESA_VK_DEVICE_SELECT=10de:2486! /home/<you>/.local/share/Steam/steamapps/common/SteamVR/bin/vrmonitor.sh %command%
```

On NVIDIA, `Flip event timeout` in the kernel log when the headset turns on can mean the card has no free display head left. Drive fewer monitors from it.

## Known issues

- USB or DisplayPort loss can crash SteamVR's compositor. Reconnect the headset and relaunch SteamVR manually. Recovery does not launch SteamVR automatically.
- Room recognition can remain pending, producing a "Guardian not found" notification. Uncover the cameras and look around; verify the boundary before playing.
- The Desktop overlay is supported on KWin only for now. Other desktops' portal capture and input are unverified and may require a picker on the monitor.
- Opening or resizing SteamVR's native VR View has triggered NVIDIA Xid 13 and compositor watchdog failures. Settings uses a Vulkan preview path; its full-resolution source still depends on VR View.
- Haptics use the native motor frequency; requested-frequency synthesis is not implemented.

## Credits and license

This is a fork of [thaytan's Monado controller-tracking branch](https://gitlab.freedesktop.org/thaytan/monado/-/tree/dev-constellation-controller-tracking). Thanks to [Monado](https://monado.freedesktop.org/) and [Basalt](https://gitlab.freedesktop.org/mateosss/basalt) upstream and their contributors. The upstream README is [README-monado.md](README-monado.md).

Monado, the driver and Desktop overlay use the [Boost Software License 1.0](LICENSE). [Rift S Settings](settings-app/LICENSE) uses MIT. Third-party files retain their own licenses in [LICENSES](LICENSES) and their source directories. OpenVR SDK headers use Valve's published BSD license.

This is an independent project, not affiliated with Meta or Valve.
