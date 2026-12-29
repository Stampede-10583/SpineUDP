# Optional: published on spine/adapter_stats by TavSLAM's process if it adds a ROS edge for
# diagnostics. The adapter itself is a library in that process, not a ROS node (Aiden, 2026-12-09).
# spine_stats forwards frames_unpaired to NetworkTables as Spine/Orin/framesUnpaired.

builtin_interfaces/Time stamp
uint64 frames_paired    # frames given a controller_timestamp
uint64 frames_unpaired  # frames dropped for having no matching trigger
