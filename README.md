# Vinyl Camera

An Android app that films the grooves of a spinning record and turns the pictures into sound. No needle, no microphone.
The idea comes from Matt Beton's [iPhone experiment](https://mattbeton.com/blog/vinyl-reconstruction.html). His script needs a
calibration file made for one recording; the engine here works all of that out from the footage itself.

## Using it
1. Put a record on the turntable at 33⅓ (45 is supported but untested). Start it spinning, with the tonearm out of the way.
2. Fix the phone on a stand 2 to 4 cm above the record, flat, over the grooves. It must not move, and mustn't sit on the platter.
3. Light the record with a bright, broad LED so that it reflects towards the lens.
4. Adjust Focus until the magnified view shows crisp stripes. When the box turns green, tap **Film the record**.
5. Wait a few minutes. The sound plays, and is saved in Music/Vinyl Camera.

If it fails, tap **Share log**: it says which step went wrong. **Retry inverted** is for lighting that makes grooves bright on dark.

## How it works (`app/src/main/cpp`)
1. `fitGeometry`: finds groove direction everywhere and straightens the picture.
2. `findRotation`: matches one turn with the next to get speed and direction.
3. `alignFrames`, `refine`: line up every frame to about a tenth of a pixel, learning lens distortion and off-centre wobble.
4. `accumulate`: averages all frames into one unrolled record, in two halves so that camera noise can be measured.
5. `trackGrooves`: follows all grooves together. The spiral must lead each groove into the next, which checks the result.
6. `demodulate`, `equalise`, `denoise`: sideways motion to sound, RIAA playback curve, noise reduction.

## Building
Needs Android SDK 35, NDK 27.2.12479018 and CMake 3.22.1: `./gradlew assembleDebug`

Desktop test tool: `g++ -O3 -ffast-math -march=native -std=c++17 -Iapp/src/main/cpp tools/cli.cpp app/src/main/cpp/{engine,align}.cpp -o vinyl_cli -lpthread`
