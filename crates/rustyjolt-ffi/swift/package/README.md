# RustyJolt for Swift

A physics engine for macOS 11 and iOS 13 or later, also in the simulator, on Apple silicon: a Rust port of [Jolt Physics](https://github.com/jrouwe/JoltPhysics). It adds less than 4 MB to an app. Needs Xcode 16 or later. The source is at <https://github.com/kkuzar/RustyJolt>.

## Add it to an Xcode project

1. Put this folder next to your project.
2. In Xcode: File > Add Package Dependencies > Add Local, and select this folder.
3. Select your app as the target of the library `RustyJolt`.
4. Write `import RustyJolt`.

In a `Package.swift`, use `.package(path: "../RustyJolt")` and the dependency `"RustyJolt"` of your target.

## Use

`Example` is a small program: `cd Example && swift run`. In an app, keep one `World` and call `step` once for each frame, not on the main thread when the world is large: the call waits until the step is done.

`World` has functions for one body, and functions for arrays of bodies, which are faster: `activeBodyEntries` gives all bodies that move.

## Precision

There are two packages with the same interface. `RustyJolt` is right for most games. With `RustyJoltDouble`, positions are exact also many kilometers from the origin, and it is a little slower. Its library and its module have the name `RustyJoltDouble` too. An app can use only one of them, because their functions have the same names in the library.

## Licences

RustyJolt has the MIT licence, see `LICENSE`. `THIRD_PARTY.txt` has the licences of the crates in the library, and `RUST.html` those of the standard library of Rust. UniFFI has the [MPL-2.0](https://www.mozilla.org/MPL/2.0/): its source is at the address in `THIRD_PARTY.txt`, and it is not changed.
