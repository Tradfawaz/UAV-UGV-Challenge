# UAV–UGV Cooperation Challenge

| Task | Status |
|---|---|
| **A** – UAV design ✅
| **B** – Tracker | 🟡 State machine done. Node waits for the starter code. |
| **C** – Debugging | ⏳ Waiting for the starter code |

## Task B – mission states

TAKEOFF → SEARCH ⇄ TRACK ⇄ HOLD → ASSIST → LAND → DONE

- **HOLD** when the UGV pose is older than 1 s; back to **TRACK** when it returns, **SEARCH** if lost over 2 s.
- **ASSIST** when the UGV stops: descend to 2 m over it.
- **LAND** 1 m beside the UGV, then disarm.
