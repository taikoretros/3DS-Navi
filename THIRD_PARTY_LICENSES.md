# Third-Party Licenses

This project links against or includes the following third-party libraries.
Their licenses and required notices are reproduced below.

-----

## libcurl

**License:** curl (MIT/X derivative)

```
COPYRIGHT AND PERMISSION NOTICE

Copyright (c) 1996 - 2026, Daniel Stenberg, <daniel@haxx.se>, and many
contributors, see the THANKS file.

All rights reserved.

Permission to use, copy, modify, and distribute this software for any purpose
with or without fee is hereby granted, provided that the above copyright
notice and this permission notice appear in all copies.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT OF THIRD PARTY RIGHTS.
IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR
OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE
OR OTHER DEALINGS IN THE SOFTWARE.

Except as contained in this notice, the name of a copyright holder shall not
be used in advertising or otherwise to promote the sale, use or other dealings
in this Software without prior written authorization of the copyright holder.
```

-----

## Mbed TLS (mbedTLS)

**License:** dual, Apache-2.0 OR GPL-2.0-or-later (version 2.28.8, devkitPro portlibs)

This project uses Mbed TLS for TLS 1.2 support (libmbedtls, libmbedx509,
libmbedcrypto). Mbed TLS is dual-licensed; **this project uses it under the
Apache License, Version 2.0**, so no GPL obligations apply. The full texts are in
`portlibs/3ds/licenses/3ds-mbedtls/LICENSE` in a devkitPro install.

```
Copyright The Mbed TLS Contributors

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
```

-----

## libpng

**License:** libpng License

```
COPYRIGHT NOTICE, DISCLAIMER, and LICENSE
==========================================

PNG Reference Library License version 2
---------------------------------------

 * Copyright (c) 1995-2022 The PNG Reference Library Authors.
 * Copyright (c) 2018-2022 Cosmin Truta.
 * Copyright (c) 2000-2002, 2004, 2006-2018 Glenn Randers-Pehrson.
 * Copyright (c) 1996-1997 Andreas Dilger.
 * Copyright (c) 1995-1996 Guy Eric Schalnat, Group 42, Inc.

The software is supplied "as is", without warranty of any kind, express
or implied, including, without limitation, the warranties of
merchantability, fitness for a particular purpose, title, and
non-infringement. In no event shall the Copyright owners or contributors
be liable for any direct, indirect, incidental, special, exemplary, or
consequential damages (including, but not limited to, procurement of
substitute goods or services; loss of use, data, or profits; or business
interruption) however caused and on any theory of liability, whether in
contract, strict liability, or tort (including negligence or otherwise)
arising in any way out of the use of this software, even if advised of
the possibility of such damage.

Permission is hereby granted to use, copy, modify, and distribute this
software, or portions hereof, for any purpose, without fee, subject to
the following restrictions:

 1. The origin of this software must not be misrepresented; you must not
    claim that you wrote the original software. If you use this software
    in a product, an acknowledgment in the product documentation would be
    appreciated but is not required.

 2. Altered source versions must be plainly marked as such, and must not
    be misrepresented as being the original software.

 3. This Copyright notice may not be removed or altered from any source
    or altered source distribution.
```

-----

## zlib

**License:** zlib License

zlib is used as a dependency of libpng.

```
Copyright (C) 1995-2022 Jean-loup Gailly and Mark Adler

This software is provided 'as-is', without any express or implied
warranty.  In no event will the authors be held liable for any damages
arising from the use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

 1. The origin of this software must not be misrepresented; you must not
    claim that you wrote the original software. If you use this software
    in a product, an acknowledgment in the product documentation would be
    appreciated but is not required.

 2. Altered source versions must be plainly marked as such, and must not
    be misrepresented as being the original software.

 3. This notice may not be removed or altered from any source distribution.
```

-----

## stb_image

**License:** Public Domain / MIT (your choice)

stb_image v2.30 is vendored in `include/stb_image_all.h`. The original
header contains a dual license at the bottom of the file. This project
treats it as MIT:

```
Copyright (c) 2017 Sean Barrett

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

-----

## libctru

**License:** zlib License

libctru is the Nintendo 3DS homebrew development library provided by devkitPro.

```
Copyright (C) 2014-2024 libctru authors

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

 1. The origin of this software must not be misrepresented; you must not
    claim that you wrote the original software. If you use this software
    in a product, an acknowledgment in the product documentation would be
    appreciated but is not required.

 2. Altered source versions must be plainly marked as such, and must not
    be misrepresented as being the original software.

 3. This notice may not be removed or altered from any source distribution.
```

-----

## citro3d

**License:** zlib License

citro3d is a GPU rendering library for the Nintendo 3DS provided by devkitPro.

```
Copyright (C) 2014-2024 fincs and citro3d contributors

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

 1. The origin of this software must not be misrepresented; you must not
    claim that you wrote the original software. If you use this software
    in a product, an acknowledgment in the product documentation would be
    appreciated but is not required.

 2. Altered source versions must be plainly marked as such, and must not
    be misrepresented as being the original software.

 3. This notice may not be removed or altered from any source distribution.
```

-----

## citro2d

**License:** zlib License

citro2d is a 2D graphics library for the Nintendo 3DS built on top of citro3d,
provided by devkitPro.

```
Copyright (C) 2017-2024 fincs and citro2d contributors

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

 1. The origin of this software must not be misrepresented; you must not
    claim that you wrote the original software. If you use this software
    in a product, an acknowledgment in the product documentation would be
    appreciated but is not required.

 2. Altered source versions must be plainly marked as such, and must not
    be misrepresented as being the original software.

 3. This notice may not be removed or altered from any source distribution.
```

-----

## Map Data

Map data displayed by this application is provided by
[OpenStreetMap](https://www.openstreetmap.org/) contributors under the
[Open Database License (ODbL) v1.0](https://opendatacommons.org/licenses/odbl/).

Street map tiles are fetched at run time from OpenStreetMap's tile servers, under
the [OSMF tile usage policy](https://operations.osmfoundation.org/policies/tiles/).
No tiles are bundled in the app.

## Road alerts data

`data/alerts_pack.bin`, which is built into the app and installed to the SD card,
is derived from [OpenStreetMap](https://www.openstreetmap.org/copyright). It is a
Derivative Database under the
[Open Database License (ODbL) v1.0](https://opendatacommons.org/licenses/odbl/):
(c) OpenStreetMap contributors.

## Routing

Routes come from the [OSRM](https://project-osrm.org/) demo server by default, using
OpenStreetMap data. That server has its own usage policy and offers no service
guarantee.

-----

## Project code (3DS Maps base)

The app is based on 3DS Maps by Oldhimaster1. The project's own license is in
`LICENSE` (MIT, Copyright (c) 2026 Oldhimaster1). The MIT notice must be kept with
copies of the software.

## Build tools (not shipped in the app)

These are used to build the app or its data. Their code is not in the 3DX or CIA.

- **Flite 2.2** (`flite`, `cmu_us_slt` voice): permissive, BSD-style (CMU and CSTR).
  Attribution is needed for the voice clips (notice below).
- **Open JTalk 1.11** and the NAIST dictionary: BSD-3-Clause (Nagoya Institute of
  Technology, with Taku Kudo and NTT for the MeCab parts). Neither is shipped.
- **makerom / bannertool** (CIA packaging): used only to build the CIA.
- **devkitARM / libctru / citro2d / citro3d / portlibs**: see above and the
  licence files under `portlibs/3ds/licenses/` in a devkitPro install.

## Voice packs (`data/voice/en.vpk`, `data/voice/ja.vpk`)

These packs are built into the app. They hold generated speech clips, not the engines.

- **English (Flite 2.2, `cmu_us_slt` voice):** the voice ships with Flite under its
  general licence (Debian's `flite` copyright file lists it under "All other files"):

  > Copyright (c) 1999-2001 by Language Technologies Institute, Carnegie Mellon
  > University. All Rights Reserved.
  >
  > Permission is hereby granted, free of charge, to use and distribute this software
  > and its documentation without restriction, including without limitation the
  > rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  > copies of this work, and to permit persons to whom this work is furnished to do
  > so, subject to the following conditions: 1. The code must retain the above
  > copyright notice, this list of conditions and the following disclaimer.
  > 2. Any modifications must be clearly marked as such. 3. Original authors' names
  > are not deleted. 4. The authors' names are not used to endorse or promote
  > products derived from this software without specific prior written permission.
  >
  > CARNEGIE MELLON UNIVERSITY AND THE CONTRIBUTORS TO THIS WORK DISCLAIM ALL
  > WARRANTIES WITH REGARD TO THIS SOFTWARE, INCLUDING ALL IMPLIED WARRANTIES OF
  > MERCHANTABILITY AND FITNESS, IN NO EVENT SHALL CARNEGIE MELLON UNIVERSITY NOR THE
  > CONTRIBUTORS BE LIABLE FOR ANY SPECIAL, INDIRECT OR CONSEQUENTIAL DAMAGES OR ANY
  > DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
  > ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN
  > CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

  The clips are speech generated with this voice, not a modified copy of it.
- **Japanese (Open JTalk with the MMDAgent "Mei" voice, `mei_normal.htsvoice`
  version 1.5):** **CC BY 3.0**, Nagoya Institute of Technology (Copyright 2009-2018).
  Credit must be given as "Japanese voice: MMDAgent Mei (CC BY 3.0)" and the licence
  linked. The app shows this credit in its About screen. The Mei 3D model is
  CC BY-NC and is **not** used.

## OpenStreetMap data (ODbL 1.0)

- `romfs/geo/abudhabi.geo` and `data/alerts_pack.bin` are **derived databases** made from OpenStreetMap
  data. Credit: (c) OpenStreetMap contributors. The licence is
  [ODbL 1.0](https://opendatacommons.org/licenses/odbl/). The app shows
  "Map data (c) OpenStreetMap contributors (ODbL)".
- **Obligations when distributing these files:** attribution (done in the app and in
  this file); the derived databases are offered under ODbL 1.0 (both files are
  published in this repository); no technical measures may restrict a recipient's access to the database.
  The app's own code is a "Produced Work" and is not under ODbL.
- Routing (OSRM demo server) and geocoding (Nominatim) are online services, governed by
  their own usage policies. No data from them is bundled.

## Map tiles

- Street tiles come from OpenStreetMap tile servers at run time. Their tile usage
  policy applies, and the attribution is shown.

## Licence summary

| Component | Licence | Binary-only release allowed? | What must be included |
|---|---|---|---|
| 3DS Maps base and this project | MIT | Yes | Copyright and MIT notice |
| libcurl 8.4.0 | curl (MIT-style) | Yes | Copyright and permission notice |
| Mbed TLS 2.28.8 | Apache-2.0 (chosen of Apache-2.0 / GPL-2.0-or-later) | Yes | Licence text, notices |
| libpng 1.6.53 | libpng licence | Yes | Copyright notice |
| zlib | zlib licence | Yes | Copyright notice |
| stb_image | MIT / public domain | Yes | Copyright and MIT notice |
| libctru, citro2d, citro3d | zlib | Yes | Copyright notice |
| Flite, Open JTalk, makerom (tools) | BSD / permissive | Not shipped | None in the app |
| MMDAgent Mei voice clips | CC BY 3.0 | Yes | Attribution and licence link |
| OpenStreetMap-derived `.geo` and `.bin` | ODbL 1.0 | Yes, if the database is offered under ODbL | Attribution, ODbL access to the database |
| OSM tiles | Tile usage policy | Tiles not bundled | Credit shown in the app |
