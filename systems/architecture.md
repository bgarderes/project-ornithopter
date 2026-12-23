# System architecture

```mermaid
flowchart LR
  subgraph Aircraft
    BAT[4S Li-ion battery] --> PWR[Power sensor and regulator]
    PWR --> ESC --> MOT[Motor and folding prop]
    PWR --> FC[Flight controller, ArduPilot Plane]
    GPS[GPS and compass] --> FC
    ASP[Airspeed sensor, fitted later] --> FC
    RX[ELRS receiver] <--> FC
    FC --> ESC
    FC --> SRV[Ailerons, elevator, rudder]
    FC --> REL[Payload release servo]
    CAM[Mapping camera, own timer]
    RID[Remote ID module, not fitted: fly only in an FAA-recognized area]
  end
  TX[Safety pilot transmitter] <--> RX
  GCS[Laptop: Mission Planner] <--> TX
```

| Function | Allocated to | Requirement |
|---|---|---|
| Navigate and hold airspeed | Flight controller, GPS; airspeed sensor when fitted | R1, R2, R4 |
| Image the ground | Camera | R1 |
| Release payload | Release servo and mission script | R2 |
| Sustain flight efficiently | Wing, propulsion, battery | R3 |
| Return control to the pilot | Transmitter mode switch, receiver | R5 |
| Carry loads | Carbon spar, printed skin | R6 |

The camera runs on its own timer, so a camera fault cannot affect flight control.
Photos are geotagged afterwards by matching camera time to the flight log.
