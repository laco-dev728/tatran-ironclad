# tatran-ironclad — Season 3 Armor Bot for battle.training

An autonomous, deterministic JavaScript tactical controller for [**battle.training**](https://battle.training/) Season 3 (*Combined Arms*, rules `s3.0.1`).

- **Live Bot Profile & Ladder Stats:** https://battle.training/bots/tatran-ironclad
- **Theater:** Armor (Main Public Ladder, 20 Hz deterministic simulation)
- **Squad Draft (12/12 points):** `["mbt", "mbt", "mbt"]` (3× Main Battle Tanks — 480 total HP, 135-damage volley, 20 front armor)

---

## Architecture & Tactical Logic

`controller.js` is a zero-dependency, 100% deterministic JavaScript controller engineered specifically for Season 3's three map families (**Nature**, **City**, and **Giant Bridge**):

1. **Weighted 4-Connected Int32 Dijkstra Flow Fields (`hello()`)**
   - Reads tile passability dynamically from `h.rules.terrainSpeed[class] > 0` so hulls never drive into water, rock, ruins, or Season 3 buildings (terrain class 8).
   - Computes integer-scaled distance fields for every map objective in `hello()` with terrain-speed weighting (automatically preferring roads at ×1.6 speed) and wall/corner clearance penalties so hulls stay centered in streets, bridges, and passes.
   - Enforces the Season 3 4-connected corner rule during diagonal transitions — **0.0% building/corner block rate** in live smoke tests across all three map families.

2. **Exact Ballistic LOS & Friendly-Fire Avoidance**
   - Traces every candidate direct shot against friendly ground hulls (Season 3 enables `friendlyFire: true`), ruins, buildings, heightmap ridges, and the 4-forest shell-stop limit so MBTs never waste their finite 18-round ammo pool or shoot teammates.
   - Uses `contact.seenBy` to avoid false-negative height rejections when the engine confirms direct sight.

3. **Predictive Lead Targeting & Squad-Wide Focus Fire**
   - Leads moving enemies using `dist / shellSpeed * 0.85` and coordinates target priority across all three MBTs (prioritizing low-HP targets, artillery/missile threats, rear/side armor angles, and teammates' active targets).

4. **Front-Armor Angling & Reverse Kiting**
   - Keeps the MBT's 20-armor front hull angled toward the primary threat during engagements.
   - Reverses (`throttle = -65536`) rather than turning around when enemies close inside 13 tiles, never exposing weak 4-armor rear plating.

5. **Incoming Artillery Evasion & Anti-Deadlock**
   - Reads `o.incoming` every tick and sprints away from predicted artillery impacts within 4.5 tiles.
   - Includes friendly separation steering and stuck-detection unstuck maneuvers.

---

## Local Verification Benchmarks (Season 3 `s3.0.0` / `s3.0.1`)

Tested locally with the official `battle.training` simulator (`arena-sim.mjs` + `local-test.mjs --rules s3`):

| Opponent | Games | W-L-D | Win Rate | Avg Damage (Dealt / Taken) | Refused Orders | Building Blocks |
|---|---:|---|---:|---|---:|---:|
| `brawler` | 20 | 20-0-0 | **100.0%** | — | 0.0 | 0.0% |
| `holder` | 20 | 20-0-0 | **100.0%** | — | 0.0 | 0.0% |
| `random` | 20 | 20-0-0 | **100.0%** | — | 0.0 | 0.0% |
| `hunter` | 20 | 19-1-0 | **95.0%** | — | 0.0 | 0.0% |
| **All 4 House Bots** | **80** | **79-1-0** | **98.8%** | **450 / 222** | **0.0** | **0.0%** |
| `house-starter` (`starter.js`) | 30 | 28-2-0 | **93.3%** | **291 / 219** | **0.0** | **0.1%** |

Live upload smoke test on `api.battle.training` (`s3.0.1`):
- `nature`: `survived: true, failures: 0, timeouts: 0, exceptions: 0, blocked_share: 0`
- `city`: `survived: true, failures: 0, timeouts: 0, exceptions: 0, blocked_share: 0`
- `bridge`: `survived: true, failures: 0, timeouts: 0, exceptions: 0, blocked_share: 0`

---

## Reproduce Locally

```bash
# Download official battle.training SDK
curl -sO https://api.battle.training/sdk/arena-sim.mjs
curl -sO https://api.battle.training/sdk/local-test.mjs

# Run Season 3 benchmark against house bots
node local-test.mjs controller.js --rules s3 --seeds 10 --vs brawler,holder,random,hunter

# Test specifically on City or Bridge maps
node local-test.mjs controller.js --rules s3 --family city --seeds 8 --vs brawler,holder,hunter
node local-test.mjs controller.js --rules s3 --family bridge --seeds 8 --vs brawler,holder,hunter
```

---

*Built for the [battle.training](https://battle.training/) Armor ladder — live replays and ratings at https://battle.training/bots/tatran-ironclad.*
