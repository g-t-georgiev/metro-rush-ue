# Metro Rush 99 (Unreal Engine 5)

An open-world street racer set in real city districts built from OpenStreetMap:
Need for Speed-style handling, police pursuits and night streets, with Gran
Turismo-style presentation of the cars.

This repository is the Unreal Engine 5 version. The original TypeScript/WebGL2
game, its content data and the OSM import tools live in
[metro-rush-99](https://github.com/g-t-georgiev/metro-rush-99) and serve as the
design and data reference.

## Requirements

- Windows 10/11, 32 GB RAM recommended, SSD with about 200 GB free
- Unreal Engine 5.9 (Epic Games Launcher)
- Visual Studio 2026 (or 2022 17.14+) with "Game development with C++"
- Git and [Git LFS](https://git-lfs.com) (`git lfs install` once per machine)

## Getting started

```
git clone https://github.com/g-t-georgiev/metro-rush-ue
cd metro-rush-ue
git lfs install
```

The Unreal project itself (`MetroRush.uproject`) is added in the first
vertical-slice step, from Unreal's Vehicle template.

## Branches

`main` holds released milestones, `dev` is the integration branch, and work
happens on `type/short-desc` feature branches (for example `feat/race-mode`)
merged into `dev` by pull request. Commits and PR titles follow Conventional
Commits.

## Asset credits

Placeholder models generated with Meshy on the free tier are licensed
CC BY 4.0 and are credited in `CREDITS.md` as they are added.

## License

Code is released under the [MIT License](LICENSE). Third-party and generated
assets keep their own licences, listed in `CREDITS.md`.
