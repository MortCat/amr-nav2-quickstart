# sensors nodes

This folder is reserved for hardware/simulator sensor communication nodes before splitting to a dedicated package.

Suggested conventions:
- One driver node per sensor or bus (example: `lidar_ethernet_driver.py`).
- Publish ROS standard message types whenever possible (`sensor_msgs`, `nav_msgs`).
- Keep device protocol parsing private inside the node; expose clean topics only.
- Put topic/port/ip/frame_id settings in ROS parameters, not hardcoded constants.
- Keep post-processing that is not protocol-specific in `nodes/adapters`.

Typical flow:
- `sensors/*_driver.py` (Ethernet/Serial/CAN I/O) -> raw topic
- `adapters/*` (format/frame/bridge conversion) -> Nav2-ready topic
