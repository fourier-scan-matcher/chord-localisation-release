# Licensing

This page gives the licence of the sources of `chord_localisation`, the obligations that a redistributed binary carries, and the terms of the test data. [Licensing](../README.md#licensing) in the README gives the summary.

## The sources and a redistributed binary

This package is MIT, but FFTW is GPL v2 or later. The library of this package links FFTW, so a binary built from these sources carries GPL terms if you redistribute it. The same holds for a program that links this library, for the released ROS package and for the Docker image. The sources of this package stay MIT. [LICENSE](../LICENSE) holds the text of the MIT licence.

## The test data

The files in `chord_localisation/test/data` are derived from public datasets under the Creative Commons Attribution 1.0 licence. [Their note](../chord_localisation/test/data/README.md) gives the credit. Only the tests use them, and they are not installed.
