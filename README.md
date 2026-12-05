# Astario Planner

A 3D orbit map and burn planner for **Astario** that runs next to the game — no mods needed. It reads
your save folder, shows your ship, its orbit and the planets, plans transfers to other bodies and
rendezvous with other ships, and
tells you exactly how to fly each burn with the game's **tracker** blocks: which tracker to set to
what, which key to hold, and when to let go — with a live countdown you can keep open on your phone.

It is a single program (`astarioplanner.exe`); nothing is installed and nothing leaves your network.

## Quick start

1. Download the archive for your system from the GitHub **Releases** page and unpack it:
   `astarioplanner-<version>-windows-amd64.zip` on Windows, `…-linux-amd64.tar.gz` on Linux (`arm64` and
   macOS builds are there too).
2. Run `astarioplanner.exe` while you play. Your browser opens the map.
3. Pick a **target** in the **Planner** tab (a body, or another ship under *Ships*) and press
   **Plan transfer** / **Plan rendezvous**.
4. Follow the **Burn guidance** at the top: set your trackers, then hold each key when the timeline
   cursor reaches it.

The planner follows whichever save the game wrote most recently, and updates every time the game
autosaves.

### Meeting another ship

Pick a ship orbiting the same body as you and press **Plan rendezvous**. The plan parks you a set
distance behind it (*stop … m behind*, 250 m by default), matched to its orbit, so you can close in
by hand. If the direct path would fly through the body's asteroid belt, the planner routes over or
under it instead (a little normal thrust at departure plus a short mid-course burn), unless that
costs much more. Belt thickness isn't in the save, so *clearance* (Advanced) sets how far above or
below the belt plane counts as clear. With a single tracker the planner can't steer over the belt
or cancel sideways drift exactly; two trackers or free aim do better.

### Changing orbit

In the **Orbit change** section of the Planner tab, pick a periapsis and apoapsis (or one of the
belt regions of the body you're orbiting) and press **Plan orbit change**. The burns go at the
apsides, in whichever order is cheapest, plus a plane change if you ask for one. With **avoid the
belt** the planner prefers a route that stays clear of the belts, tilting the orbit a few degrees
within the same burns. Belt regions are the bands of each ring listed in the save, equal widths
from the inner edge out.

### Ion cruise

For ships with both main engines and ion thrusters: the main engines do the escape, capture and
plane change, and the ion drive flies the long burns in between (accelerate, coast, brake). Each
burn says which thrusters it fires. Meant for free aim: the cruise is re-tuned after every
autosave, or every few minutes when a client streams live ship state (`{"type":"live", …}`, see
`LiveMsg` in [`web/src/protocol.ts`](web/src/protocol.ts)).

### On your phone

The planner prints its network address on start, e.g. `http://192.168.1.20:8724/`. Open that on your
phone (same Wi-Fi) for a full-screen burn guide: a timeline with one block per key (FORWARD, RIGHT…),
a moving cursor, and a big "HOLD FORWARD · release in 0:12.3". Plans made on the computer appear on
the phone automatically. Windows may ask to allow the program through the firewall the first time —
allow it on private networks.

Tap **Keep screen on** in the burn guide so your phone doesn't sleep mid-burn (browsers only allow
this after a tap; switching apps may turn it off — the button shows the current state).

## How it works

- **Ships and planets** come from the save: positions, velocities, orbits, docked ships.
- **Mass, thrust and Δv** are computed from your ship's blocks, tank contents and fuel plumbing
  (which tanks actually feed which thrusters), using the game's own formulas.
- **Time** between autosaves is estimated: the planner assumes the game runs at normal speed since
  the last save. Every new autosave re-syncs it. The guidance shows how old the last autosave is.
- **After a burn**, the next autosave triggers an automatic **course correction**: the plan is
  recomputed from where you actually are. Corrections under one second of thrust are skipped.
- **Circularizing** (capture, final orbit, the Circularize buttons) uses the game's **orbit lock**:
  the guide just says when to switch it on and when the orbit is circular.
- **Your plan is remembered** per save (in `%APPDATA%\AstarioPlanner\plans`), so restarting the
  planner — or switching back to a save — brings it back.

### Flight control

| Setting | What you need | Burns |
|---|---|---|
| **2+ trackers** | two (or more) trackers facing different directions | any direction; keys are pressed one after another, 1 s apart |
| **1 tracker** | one tracker | prograde / retrograde only |
| **Free aim** | (advanced) | fixed-direction burns, flown by hand |

The planner picks the best one your ship supports. With two trackers set to **Prograde** and
**Zenith**, the ship's attitude follows your orbit during the burn; on an eccentric orbit the game
settles halfway between the two, which the planner accounts for.

Which tracker goes on Prograde, which on Zenith, and whether either is **inverted** is chosen per
burn so your strongest engines do the work. For example, a ship with its main engines at the back
flies a retrograde burn with the forward tracker on *inverse* Prograde and holds forward thrust.
Burn guidance says when the settings change from the previous burn. Trackers a burn doesn't use are
listed as **Off**. Orbit-lock (circularize) burns get tracker settings too: the lock only fires
thrusters and never turns the ship, so the trackers aim the ship first. The setup is picked from
the whole correction the lock will make, including the radial part on an eccentric orbit, so the
slowest direction gets the strongest thrusters available.

### Start and stop cues

Instructions also give HUD cues: start when the **longitude** at the top of your screen reads a value,
and release the last key when **v** reaches a value. These don't depend on the time estimate.

## Limits

- No game control: you fly the burns; the planner only plans and counts down.
- Between autosaves the planner can't know about burns or time warp; it assumes the plan was flown and
  re-syncs on the next save. Save manually before an important burn to re-sync.
- Monopropellant and plasma thrust estimates haven't been checked against an in-game burn
  yet.

## Options

```
astarioplanner.exe [-port 8724] [-bind <addr>] [-open=false] [-craft <uid>] [saveDir | savesFolder]
```

- `savesFolder` (default `%USERPROFILE%\AppData\LocalLow\Ondrej Hroch\Astario\saves`): follow the most
  recently written save. Pass a single save folder to stick to that save.
- `-port`: web port (default 8724). `-bind`: listen on one address only (default: all).
- `-open=false`: don't open the browser. `-craft <uid>`: show a ship other than the one you're in.
- `-version`: print the version.

Linux (Proton): run `astarioplanner` and pass the saves folder inside the game's Proton prefix, e.g.
`…/steamapps/compatdata/<appid>/pfx/drive_c/users/steamuser/AppData/LocalLow/Ondrej Hroch/Astario/saves`.

## Troubleshooting

- **"cannot listen on port 8724"** — another copy is running; close it or use `-port 8725`.
- **"no Astario saves found"** — pass your saves folder as the argument.
- **Clock / longitude don't match the game** — the planner header shows the predicted HUD readout
  ("HUD now: …"); if it drifts, the game probably paused or warped since the last autosave. Save
  manually to re-sync.
- **Phone can't connect** — use the network address printed in the console (not `localhost`) and
  allow the program through the Windows firewall.

## Development

| Path | What |
|---|---|
| repo root | The server (Go, `package main`): reads the save, follows autosaves, owns the plan and serves the map over HTTP and `/ws`. |
| [`orbit/`](orbit/) | The orbit engine: patched-conic predictor with finite burns, transfer, rendezvous and orbit-change planners, tracker burn schedules, HUD clock. |
| [`web/`](web/) | The browser client (TypeScript + three.js). Wire format: [`web/src/protocol.ts`](web/src/protocol.ts). |
| `content.json.gz` | Block, thruster, material and propellant figures the server needs for mass and thrust (gzipped JSON). Embedded; `-content <file>` (plain or gzipped) overrides it. Updated by the maintainer after game updates. |

The server owns the plan: every page (and anything else that connects to `/ws`) sees the same
maneuver nodes, burn schedules and prediction, and changes made on one device show up on all.

Requires Go 1.23+ and Node 20+.

```sh
go test ./...          # orbit math, planners, tracker burns, clock, server session
./build.sh             # or .uild.ps1 on Windows: web client + embedded binary → astarioplanner(.exe)
cd web && npm ci && npm run dev   # Vite on :5173, proxying /ws to a running astarioplanner on :8724
```

A plain `go build` works too, but without the web client embedded (it warns on start); pass
`-web web/dist` to serve a separately built client.

CI (`.github/workflows/ci.yml`) builds the web client and runs the Go tests on Linux and Windows for
every push and pull request. To release, push a version tag (`git tag v0.1.0 && git push origin
v0.1.0`): `.github/workflows/release.yml` builds Windows, Linux and macOS (amd64 and arm64) with the
web client embedded and publishes a GitHub release with the archives and their SHA-256 sums.

## License

MIT, see [LICENSE](LICENSE). Third-party licenses: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
Not affiliated with or endorsed by the developers of Astario.
