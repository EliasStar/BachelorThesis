# Autopilot

ESP-IDF Version: 5.5.0
Device Target: esp32s3

## Building the Container Image
From the root directory of the repository, run:
```sh
docker build -t qemu-autopilot -f Containerfile .
```

If you have the Docker VS Code extension, you should now see `qemu-autopilot` in the images tab.

## Running the Container
Run the following command from the root directory of your IDF project:
```sh
docker run --rm -it -v .:/autopilot:Z qemu-autopilot
```

## Debugging using the container
Simply run the container using
```sh
docker run --rm -it  -p 3333:3333 -v .:/autopilot:Z qemu-autopilot qemu --gdb monitor
```

After this, you can press the debug button in the debugging tab in VSCode and run the "Attach" configuration.
Now you can debug in VSCode as usual :>

## License
Autopilot - configurable HSM-based autopilot for hydrofoil sailboats
Copyright (C) 2025 Kira and Elias

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU Affero General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU Affero General Public License for more details.

You should have received a copy of the GNU Affero General Public License
along with this program. If not, see <https://www.gnu.org/licenses/>.
