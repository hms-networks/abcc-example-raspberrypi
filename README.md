# abcc-example-raspberrypi

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE) ![Hardware](https://img.shields.io/badge/Hardware-Raspberry_Pi-C51A4A?logo=raspberrypi&logoColor=white) [![CMake](https://img.shields.io/badge/CMake-3.11%2B-064F8C?logo=cmake&logoColor=white)](https://cmake.org/download/)

This is a stand-alone example application using the Anybus CompactCom Driver API ([abcc-driver-api](https://github.com/hms-networks/abcc-driver-api)) ported to the [Anybus CompactCom Adapter Board - Module to Raspberry Pi](https://www.hms-networks.com/p/029860-b-anybus-compactcom-adapter-board-module-to-raspberry-pi) evaluation platform.

### Purpose

To enable easy evaluation and inspiration to [Anybus CompactCom](https://www.hms-networks.com/embedded-network-interfaces) prospects.

## Contents
- [Prerequisites](#prerequisites)
- [Cloning](#cloning)
- [Build and run](#build-and-run)
  - [CMake](#alternative-1-cmake) ([options](#cmake-options))
  - [Make](#alternative-2-make)

## Prerequisites

### Hardware

- A Raspberry Pi 3 model B+ and later
- An [Anybus CompactCom Adapter Board - Module to Raspberry Pi](https://www.hms-networks.com/p/029860-b-anybus-compactcom-adapter-board-module-to-raspberry-pi) with an Anybus CompactCom module attached, mounted on a Raspberry Pi.

### System

- This example application shall be built for and run in a Linux environment, like the Raspberry Pi OS.

### `libgpiod`

The library libgpiod-dev V2.x.x is required, together with its development files (the `libgpiod-dev` package).

#### For Raspberry Pi OS V6.x (Debian 13 "Trixie" based)

Install the library with the following command. Use the `sudo` prefix as suggested below if your user is not authorized for this installation.
```
sudo apt install libgpiod-dev
```

#### For Raspberry Pi OS V5.x (Debian 12 "Bookworm" based)

A backported version of libgpiod-dev V2.x.x is available. Here's how to install it. First, add the backports repository to your sources list by running
```
echo "deb https://deb.debian.org/debian bookworm-backports main" | sudo tee /etc/apt/sources.list.d/bookworm-backports.list
```
then update your package list with
```
sudo apt update
```
With these preparations, you can install libgpiod-dev V2.x.x by running
```
sudo apt install -t bookworm-backports libgpiod-dev
```
Use the `sudo` prefix as suggested above if your user is not authorized for this installation.

#### How to check your version of Raspberry Pi OS

```
lsb_release -d
```

### CMake

- If you do not yet have CMake and want to use it for building, install it with the following command. Use the `sudo` prefix as suggested below if your user is not authorized for this installation.
```
sudo apt install -y cmake
```
The project itself requires CMake 3.11 or later. The `cmake -B build` commands below use the `-B` option, which requires CMake 3.13 or later. This is already the case for the CMake version in Raspberry Pi OS.

### Git

- Of course, you will need to have Git installed. See [this tutorial](https://github.com/git-guides/install-git) on how to install Git.

### Enable SPI or Serial Interface on your Raspberry Pi

#### For RPi OS V6.x (Debian 13 "Trixie" based)

In the Raspberry Pi OS GUI, click on the Raspberry Pi icon in the top-left corner of the screen. Navigate to **Preferences > Control Centre** and type your password if prompted. Then go to **Interfaces** and for
- SPI: enable **SPI**.
- Serial Interface: enable **Serial Port** and disable **Serial Console**.

  ![Raspberry Pi Trixie Control Centre](docs/images/RPi_Control_Centre.jpg)

#### For RPi OS V5.x (Debian 12 "Bookworm" based)

In the Raspberry Pi OS GUI, click on the Raspberry Pi icon in the top-left corner of the screen. Navigate to **Preferences > Raspberry Pi Configuration** and type your password if prompted. Then go to **Interfaces** and for
- SPI: enable **SPI**.
- Serial Interface: enable **Serial Port** and disable **Serial Console**.

## Cloning

### Flag? What flag?

This repository contains the three submodules [abcc-driver-api](https://github.com/hms-networks/abcc-driver-api), [abcc-driver](https://github.com/hms-networks/abcc-driver) and [abcc-abp](https://github.com/hms-networks/abcc-abp) that must be initialized. Therefore, pass the flag `--recurse-submodules` when cloning.

```
git clone --recurse-submodules https://github.com/hms-networks/abcc-example-raspberrypi.git
```

> :warning: Do not use the "Download ZIP" link (found under the green "Code" button at the top of this page) as it does not include the bundled submodules.

#### (In case you missed it...)

If you did not pass the flag `--recurse-submodules` when cloning, the following command can be run:
```
git submodule update --init --recursive
```

## Build and run

### Alternative 1: CMake

To configure and build in one go, run the following command in the repository root:
```
cmake -B build && cmake --build build
```
This builds the default ADI example (`speed_example`) in the `build/` folder.

> :bulb: If you built another ADI example in `build/` before, that one is built again. Delete the `build/` folder to start over with the default, or see [CMake options](#cmake-options) below.

Run the compiled executable:
```
./build/raspberry_pi_example_project
```

#### CMake options

Options are passed to the configure step with `-D<option>=<value>`.

| Option | Values | Default | Description |
|--------|--------|---------|-------------|
| `ADI_EXAMPLE` | `speed_example`, `simple16`, `separate16`, `alltypes` | `speed_example` | The ADI example to build. |
| `CMAKE_BUILD_TYPE` | `Release`, `Debug` | `Release` | The build type. |

#### Selecting an ADI example

An *ADI* (Application Data Instance) is a data item in the host application that the Anybus CompactCom module makes available on the industrial network. Some ADIs are mapped to the cyclic process data (the I/O data that the PLC reads and writes continuously). Others can only be accessed on request. Each ADI example defines its own set of ADIs, with their data types, sizes and process data mapping.

Choosing another example therefore changes the process data the PLC sees, such as which values and how many bytes. Therefore, each example also brings its own network configuration files in `build/cfg_files/`. Import the files of the example you built into your PLC engineering tool, so that they match.

The ADI examples are located in the `ADI_examples/` folder, and each folder name is a valid value for `ADI_EXAMPLE`:

| Example | Description |
|---------|-------------|
| `speed_example` | Two UINT16 ADIs representing speed and reference speed of a motor, both mapped as cyclical process data. |
| `simple16` | An array of 16 bit values. The same array is used for output and input data, so the output data of the PLC is mirrored. |
| `separate16` | Separate arrays of 16 bit values for read and write process data, with callbacks that copy the data from the network and count reads. |
| `alltypes` | 20 ADIs demonstrating all supported data types, including structured data types. |

For example, to build the `simple16` example:
```
cmake -B build -DADI_EXAMPLE=simple16 && cmake --build build
```
An unknown name stops CMake with a list of the valid options. The selected example is used directly from `ADI_examples/<name>/`, including its `abcc_driver_config.h`. At the end of the build, the selected example, its driver configuration file and the cfg-files folder are printed again, so they are easy to find among the compiler output.

> :bulb: The selection is stored in the build folder. To switch to another example, run CMake again with a different `ADI_EXAMPLE` value and then build. Only what has changed is recompiled.

#### Debug build

A `Release` build is made unless you say otherwise. To build with debug information:
```
cmake -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build
```
Like the ADI example, the build type is stored in the build folder. To go back to the default, delete the `build/` folder (or run `cmake -B build -U CMAKE_BUILD_TYPE`).

#### Network configuration files for PLC engineering tools

The configuration files that describe the process data of the selected example can be found in `build/cfg_files/`, ready to be imported into your PLC engineering tool. The folder always matches the currently selected ADI example, and a `README.txt` in it states which one that is.

### Alternative 2: Make

Run the *Makefile* in the repository root to compile a release build:
```
make
```
Run the compiled executable:
```
./build/release/raspberry_pi_example_project
```
For a debug build, run `make debug` and then `./build/debug/raspberry_pi_example_project`.

> :bulb: The *Makefile* does not support the `ADI_EXAMPLE` option. It always builds the ADI example and driver configuration found in `src/`. Use CMake to select between the ADI examples.

:tada: The project should now build and run!

### (Nothing is happening...) :thinking:

Make sure that the SPI or serial interface is enabled on your Raspberry Pi configuration and that your CompactCom is attached correctly. See the [Adapter Board for Raspberry Pi INSTALLATION GUIDE](https://hmsnetworks.blob.core.windows.net/nlw/docs/default-source/products/anybus/manuals-and-guides---manuals/hms-scm-1202-225.pdf?sfvrsn=8c728ed7_4) for more details.
