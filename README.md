# Helicopter camera for Assetto Corsa

TV helicopter chase camera, flown from the track's AI line.

- Works on any circuit with an AI line.
- Same place on track, same shot, live or in a replay.
- Frames a car within 20 m together with yours.
- Glides to a car close by, cuts to one far away.

Needs Custom Shaders Patch (CSP). Developed on 0.3.2-preview67; older versions are untested.

## Install

1. Extract the zip from [Releases](../../releases) into your Assetto Corsa folder, so the `extension` folders merge.
2. In Content Manager, open **Settings → Custom Shaders Patch → Camera: General** and turn on **Allow first chase camera** (or second).
3. In **Camera: Chase**, enable that chase camera and pick **Helicopter** as its script.
4. In game, cycle to that chase camera.

## Limits

- Point-to-point tracks, and tracks without an AI line, get a plain high chase view.
- The flight does not avoid trees, hills or buildings.
- Planning adds about 0.3 s to loading on most tracks, up to about 10 s on very long ones.
