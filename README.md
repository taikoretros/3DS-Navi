# 3DS Navi

Car navigation for the Nintendo 3DS: an OpenStreetMap street map, place search, turn-by-turn routes with voice guidance (English or Japanese), a speedometer, a tilted bird's-eye map with a 3D city view, and speed camera alerts. The 3DS has no GPS, so it uses your phone's position over Wi-Fi.

For the PSP Go version, see [GoNavi](https://github.com/taikoretros/GoNavi).

Based on [3DS Maps](https://github.com/Oldhimaster1/3ds-Google-Maps) by Oldhimaster1.

## Install

**Scan to install with FBI:** open FBI on the 3DS, choose **Remote Install**, then **Scan QR Code**, and scan this:

<img src="install_qr.png" alt="QR code: download link for 3ds_navi.cia" width="200">

Or download from [Releases](https://github.com/taikoretros/3DS-Navi/releases/latest):

- `3ds_navi.cia`: install with FBI, then start it from the HOME Menu.
- `3ds_navi.3dsx`: copy to `sdmc:/3ds/` and start it from the Homebrew Launcher.

Then connect the 3DS to Wi-Fi.

## Connect your phone

Put the 3DS and the phone on the same network (in a car, the phone's hotspot set to 2.4 GHz). Then either:

- **Web page:** tap **Connect Phone**, scan the QR code and allow location. Accept the certificate warning once (each 3DS makes its own certificate). Keep the page open. The link carries a pairing code, so other devices on the network can't send positions.
- **Phone app:** run GPS2IP (iPhone) or gpsdRelay (Android) on port 11123. The 3DS finds it on its own, even with the phone locked.

## Controls

| Input | Action |
|---|---|
| D-Pad, Circle Pad, drag | Move the map |
| X / Y | Zoom in / out |
| A | Follow on or off |
| B | Connect phone, or close a screen |
| L | Repeat the last instruction |
| SELECT | Night mode |
| START | Exit |

The bottom screen has Navigate, Speedo, Mark (save a camera or bump) and More (settings).

## Build

With [devkitPro](https://devkitpro.org/wiki/Getting_Started) installed:

```bash
dkp-pacman -S 3ds-dev 3ds-curl 3ds-mbedtls 3ds-libpng
make
```

`cia/build_cia.sh` makes the `.cia` (needs `makerom` and `bannertool`).

## Credits

MIT licence, see [LICENSE](LICENSE). Libraries and voices: [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

Map data © OpenStreetMap contributors (ODbL). Routes by OSRM, search by Nominatim.

Maps, search and speed camera downloads use HTTPS with certificate checks. Routes use plain HTTP, because the OSRM server only accepts TLS 1.3, which the 3DS's TLS library can't do, so a route's start and end are visible on the network.

GPS speed is an estimate and road alerts can be wrong or missing. Follow the road signs and don't use the app while driving. Not connected to Nintendo or any car navigation maker.
