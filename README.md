# rtklib2-rust

An open-source Rust library for standard and precise GNSS positioning. It is a
rewrite of RTKLIB in Rust. The aim is a library that GNSS engineers can use in their
own projects with little effort.

## Status

Early work. Slices S2 and S3 of the first milestone work: the crate `rtklib2` reads
RINEX 2 and RINEX 3 observation and navigation files, computes a single point position
for each epoch with the pseudoranges of GPS, GLONASS, Galileo, BeiDou and QZSS (with an
optional RAIM check), estimates the receiver velocity from the Doppler measurements and
writes a `.pos` file in the format of RTKLIB (without the velocity columns). Each epoch
of the stored data sets (GPS data of slice S2 and one hour of the station STR1 of
Geoscience Australia) agrees with the C program RTKLIB-EX within the tolerances of the
tests, and the `.pos` file written for the GPS data is compared with the stored C file
line by line (a standard deviation can differ in the last digit, because C stores it as
`float`). NavIC follows the rules of the C program, but no stored data set checks it.
RTK and more file formats come next.

The Cargo checks run on GitHub Actions on Linux, macOS and Windows, each on x86-64 and
ARM64. The libraries build for Android and iOS; nothing is linked or run there. The
crate `rtklib2-core` also builds without `std` (feature `libm`) for the bare-metal
target `thumbv7em-none-eabihf`; nothing runs there.

## Origin and thanks

This project is based on [RTKLIB](https://github.com/tomojitakasu/RTKLIB) by
Tomoji Takasu. The fork RTKLIB-EX comes from the RTKLIB branch `rtklib_2.4.3`
(version 2.4.3 b34). The reference of this port is the fork
[RTKLIB-EX](https://github.com/rtklibexplorer/RTKLIB), tag `v2.5.1`.

Many thanks to Tomoji Takasu for writing RTKLIB and for sharing it with the GNSS
community as open source. This project would not exist without that work.

Many thanks also to rtklibexplorer and to the contributors of RTKLIB-EX for
their work on the fork.

## Programs

`rtklib2-gui` is a desktop program for u-blox receivers. It shows the fix, the
signals, the sky, a dashboard, the device and the messages. It records the bytes
that it reads to a file, and it reads and changes the configuration of the
receiver. It is a program, not part of the library, and it is not published on
crates.io.

Start it with `cargo run -p rtklib2-gui --release`. It needs Rust 1.95 or newer.

The program is built and its tests run on Linux, macOS and Windows, each on x86-64
and ARM64. It was tried with a u-blox ZED-F9P (HPG 1.32) over USB on macOS: the
connection, the fix and sky views, the dashboard and device views, and the
recording of the bytes. The configuration screen is checked by unit tests. Its
writes to the BBR and Flash layers, the return to defaults and the resets have not
been tried on a receiver. No other receiver and no other system with a receiver was
checked.

## License

This project is under the BSD 2-Clause License. See the file `LICENSE`.
RTKLIB and RTKLIB-EX are also distributed under the BSD 2-Clause License,
Copyright (c) 2007-2020, T. Takasu.
