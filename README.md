# Stage Fly Planner

Minimal PyQt-based drone map viewer with Local NED visualization, field calibration, and MAVLink mission planning.

## Features
- Real-time Local NED map with grid and background field image  
- MAVLink telemetry (LOCAL_POSITION_NED, ATTITUDE, GPS_GLOBAL_ORIGIN)  
- Click-to-navigate using `SET_POSITION_TARGET_LOCAL_NED`  
- EKF origin tools + field georeferencing  
- Mission editor with TAKEOFF / WAYPOINT / RTL / LAND  
- Drag-to-edit mission markers directly on the map  
- Optional PSN data simulator for offline testing  

## Requirements
- Python 3.8+  
- Install dependencies: `pip install PyQt5 pymavlink`

## Quick Start
1. Install dependencies: `pip install PyQt5 pymavlink`  
2. Run the viewer: `python main.py`  

- Place **stadium.png** next to the script (40 m × 20 m map).  
- Left-click to command a target.  
- Right-click to set origin or add mission waypoints.  
- Open the Mission Plan panel from the toolbar.  

## Environment Variables (optional)
- `MAVLINK_ENDPOINT` – MAVLink connection string  
- `ENABLE_VIEWER_SIM=1` – enable PSN simulator  
- `MAV_LOCAL_POS_HZ` – requested `LOCAL_POSITION_NED` rate  

## License
MIT
