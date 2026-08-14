# twist_mux arbitration analysis

Priorities: **safety=100 > joystick=90 > navigation=10**, timeout 0.5 s  
Signatures: nav=(0.1, 0.0) joy=(0.2, 0.5) safety=(0.0, 0.0)

| phase | inputs active | expected | observed | result |
|---|---|---|---|---|
| 1_nav_only | nav | nav | nav | PASS |
| 2_nav+joy | joy,nav | joy | joy | PASS |
| 3_nav+joy+safety | joy,nav,safety | safety | safety | PASS |
| 4_drop_safety | joy,nav | joy | joy | PASS |
| 5_drop_joy | nav | nav | nav | PASS |
| 6_idle | none | silent | silent (output ceased) | PASS |

## Switch latency

| transition | measured (s) | expected |
|---|---|---|
| 1_nav_only → 2_nav+joy | 0.003 | ~0.00 (preempt) |
| 2_nav+joy → 3_nav+joy+safety | 0.002 | ~0.00 (preempt) |
| 3_nav+joy+safety → 4_drop_safety | 0.467 | ~0.50 (timeout) |
| 4_drop_safety → 5_drop_joy | 0.468 | ~0.50 (timeout) |
| 5_drop_joy → 6_idle | -0.033 | ~0.50 (timeout) |
