# Hospital-Delivery-Robot

MATLAB simulation of an autonomous **hospital delivery/service robot** that navigates between rooms while avoiding walls and handling dynamic obstacles.

**Features:**
- Realistic 150×150 m hospital floor plan with 10 selectable rooms  
- Global path planning using optimized **A*** (8-connected)  
- Robot radius inflation + safe wall clearance  
- Two types of dynamic obstacles:
  - **Temporary** (e.g. person / trolley) → wait 5 seconds → continue  
  - **Permanent** (e.g. broken equipment) → wait 5 s → local reroute  
- Reactive obstacle & wall proximity avoidance  
- Real-time visualization (planned vs actual path, reroute path)  
- Motion analysis plots (linear velocity, wheel speeds, distance, heading)  
- Final summary statistics: time, distance travelled, average speed, stops, efficiency, event log

## Demo Output Figures

- **Map 1** – Hospital layout with numbered rooms  
- **Map 2** – Live navigation (planned path, actual path, obstacles)  
- **Map 3** – Final path comparison + navigation statistics  
- **Map 4** – Velocity profiles, wheel speeds, cumulative distance, orientation

## Requirements

- MATLAB R2019b or newer  
- Navigation Toolbox recommended (but the code mostly works without it)

## How to Run

1. Clone or download the repository
2. Open MATLAB and set the current folder to the project directory
3. Run the main script:

```matlab
robotics_main
