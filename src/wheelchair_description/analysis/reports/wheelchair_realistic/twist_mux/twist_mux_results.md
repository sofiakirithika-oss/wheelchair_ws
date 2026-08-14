# Realistic model - twist_mux arbitration analysis

Priority: safety_stop(100) > joystick(90) > navigation(10), timeout 0.5 s

| phase | expected winner | observed | result |
|---|---|---|---|
| 1 nav only | navigation | navigation | PASS |
| 2 +joystick | joystick | joystick | PASS |
| 3 +safety | safety/none | safety/none | PASS |
| 4 -safety | joystick | joystick | PASS |
| 5 -joystick | navigation | navigation | PASS |
| 6 -all | silent | silent | PASS |

**Overall: ALL PASS**
