# The Flukt logo

Open `preview.png` first: it shows every version in this folder.

## Which file to use

| For | File |
|---|---|
| An app or taskbar icon on Windows | `app-icon/flukt.ico` |
| An app icon on macOS | `app-icon/flukt.icns` |
| A website's icon | `app-icon/flukt.svg` (or `flukt.ico`); in a browser tab, `app-icon/dark/flukt-icon-dark-small.svg` |
| The logo in an app, on a website or in documents, on a light background | `logo/flukt-logo-horizontal-color.svg` |
| The same on a dark background | `logo/flukt-logo-horizontal-color-on-dark.svg` |
| Square spaces (a splash screen, a profile picture, an about box) | `logo/flukt-logo-stacked-color.svg` |
| Only the "F", without the name | `mark/flukt-mark-color.svg` |
| Printing in one colour, engraving, stamps, watermarks | the files with "mono" in the name |

If a program does not take `.svg`, use the `.png` of the same name in the `png` folder next to it.

## File types

- `.svg`: the masters. Vector drawings, sharp at any size; use them wherever the program takes them.
- `.png`: pixel images with a transparent background, for programs that cannot open `.svg` (Word, PowerPoint, email signatures).
- `.ico`: the Windows icon. One file holds the 16, 24, 32, 48, 64, 128 and 256 px versions, and Windows picks the right one.
- `.icns`: the macOS icon, the same idea for the Mac.

## Folders

- `logo/`: the mark and the name "Flukt". *Horizontal* has the mark to the left of the name, *stacked* above it. *color* is for light backgrounds, *color-on-dark* for dark ones; *mono-dark* is one colour for light backgrounds, *mono-white* one colour for dark or coloured backgrounds. `png/` has each in a large and a small size.
- `mark/`: only the folded "F". `flukt-mark-color-small.svg` is a simpler drawing (no flight path, no arrowhead) for when the mark is shown smaller than about 48 px.
- `app-icon/`: `flukt.ico`, `.icns` and `.svg` are the default (a dark tile). The folders hold alternatives: `dark/` (the same as the default), `light/` (a white tile), `blue/` (a blue tile) and `transparent/` (no tile, only the mark). Each has `.ico`, `.icns`, `.svg`, and `png/` in sizes from 16 to 1024 px. The small sizes (48 px and below) use the simpler drawing, so that the "F" stays readable.

The name is drawn as shapes, not as text, so the files look the same on every computer and need no font.

## The idea

A letter folded from flat panels, a dotted path and one coral accent. The dotted path is a flight: it launches at the foot of the F, climbs, turns and cruises along the top arm, and ends in the coral arrowhead (a plane, rocket or missile, whichever you like). The sky-blue lower arm is the atmosphere, the violet upper arm is space.

## Colours

| | |
|---|---|
| Stem blue | `#2456D6` |
| Space violet | `#6548EE` |
| Sky blue | `#35B5F2` |
| Coral | `#FF6B4A` |
| Ink (text) | `#0F1436` |
| Dark background, dark tile | `#0B1030` |

The name is set in Manrope ExtraBold (free, from Google Fonts), with the letters slightly closer together.

## Rules of thumb

- Keep some empty space around the logo, about the width of the stem of the "F".
- Do not stretch it, recolour single panels or add effects.
- On photos or busy backgrounds, use a mono version or put the logo on a plain tile.

## Where Flukt uses them

- `README.md`: `logo/flukt-logo-horizontal-color.svg`, and `flukt-logo-horizontal-color-on-dark.svg` in a dark theme.
- The browser demonstration (`cmake/MakeDemo.cmake`) and [WebFlukt](https://github.com/cstausland/webflukt): `app-icon/dark/flukt-icon-dark-small.svg` as the page's icon.
- The MATLAB toolbox (`bindings/matlab/package_toolbox.m`): `mark/png/flukt-mark-color-1024.png` as its image, which MATLAB File Exchange and the Add-On Explorer show in a square.

## License

The MIT license of this repository covers Flukt's code and documentation, not its name and logo. You may use the name and the files in this folder, unaltered, to refer to Flukt: in an article or a talk, or to say that a program works with Flukt or is built on it. Do not use them as the name or logo of another project or product, a fork of Flukt included, or in a way that suggests that Flukt's author endorses it.
