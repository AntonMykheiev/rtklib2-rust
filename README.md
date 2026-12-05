# rtklib2-rust

An open-source Rust library for standard and precise GNSS positioning. It is a
rewrite of RTKLIB in Rust. The aim is a library that GNSS engineers can use in their
own projects with little effort.

## Status

Early work. Slice S2 of the first milestone works: the crate `rtklib2` reads RINEX 2
observation and GPS navigation files, computes a single point position (GPS only) for
each epoch and writes a `.pos` file in the format of RTKLIB. Each epoch of the stored
GPS data set agrees with the C program RTKLIB-EX within the tolerances of the tests,
and the written `.pos` file is compared with the stored C file line by line (a
standard deviation can differ in the last digit, because C stores it as `float`). More
satellite systems, RTK and more file formats come next.

The Cargo checks run on GitHub Actions on Linux, macOS and Windows, each on x86-64 and
ARM64. The libraries build for Android and iOS; nothing is linked or run there.

## Origin and thanks

This project is based on [RTKLIB](https://github.com/tomojitakasu/RTKLIB) by
Tomoji Takasu. The fork RTKLIB-EX comes from the RTKLIB branch `rtklib_2.4.3`
(version 2.4.3 b34). The reference of this port is the fork
[RTKLIB-EX](https://github.com/rtklibexplorer/RTKLIB), tag `v2.5.1`.

Many thanks to Tomoji Takasu for writing RTKLIB and for sharing it with the GNSS
community as open source. This project would not exist without that work.

Many thanks also to rtklibexplorer and to the contributors of RTKLIB-EX for
their work on the fork.

## License

This project is under the BSD 2-Clause License. See the file `LICENSE`.
RTKLIB and RTKLIB-EX are also distributed under the BSD 2-Clause License,
Copyright (c) 2007-2020, T. Takasu.
