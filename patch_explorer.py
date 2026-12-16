"""Patches the MBot team's frontier explorers for this stack (the image's build runs it):
- /map, /navigate_to_pose relative (they resolve in the robot's namespace);
- the result callback read nav2's GetResult response wrongly on Jazzy (status = the result message's 'result' field,
  never 1): every goal logged as failed though bt_navigator reported 'Goal succeeded'. Now the response's status
  against action_msgs GoalStatus.STATUS_SUCCEEDED (4). Both branches explore on, as theirs.
- the wavefront explorer starts its search from the robot's own map cell and, when that cell is not free, waited for a
  map in which it is: forever when the robot had stopped there, as slam_toolbox adds a scan only after 0.1 m or 0.2 rad
  of travel. A robot whose rays ahead run out of range (no return within 12 m: an atrium) drives onto cells no ray has
  crossed yet and can stop on one (Robotics Building atrium, 2026-12-16: stalled after 3 minutes). Now it starts from
  the nearest free cell within 0.5 m and explores on."""
import glob
import sys

for path in glob.glob(sys.argv[1] + "/*_frontier_explorer.py"):
    s = open(path).read()
    s = s.replace("'/map'", "'map'").replace("'/navigate_to_pose'", "'navigate_to_pose'")
    old = """        result = future.result().result
        status = result.result if hasattr(result, 'result') else None
        
        if status == 1:  # SUCCEEDED"""
    new = """        status = future.result().status  # action_msgs/GoalStatus
        
        if status == 4:  # GoalStatus.STATUS_SUCCEEDED"""
    if old in s:
        s = s.replace(old, new)
        print("patched result callback:", path)
    old = """        robot_gx, robot_gy = self.get_robot_position_grid()

        if robot_gx is None or occupancy[robot_gy, robot_gx] != 0:"""
    new = """        robot_gx, robot_gy = self.get_robot_position_grid()
        if robot_gx is not None and occupancy[robot_gy, robot_gx] != 0:
            # on a cell the map does not have as free yet: start from the nearest free cell within 0.5 m
            r = max(1, int(round(0.5 / self.map.info.resolution)))
            y0, x0 = max(0, robot_gy - r), max(0, robot_gx - r)
            fy, fx = np.nonzero(occupancy[y0:robot_gy + r + 1, x0:robot_gx + r + 1] == 0)
            if len(fx):
                k = int(np.argmin((fx + x0 - robot_gx) ** 2 + (fy + y0 - robot_gy) ** 2))
                robot_gx, robot_gy = int(fx[k] + x0), int(fy[k] + y0)

        if robot_gx is None or occupancy[robot_gy, robot_gx] != 0:"""
    if old in s:
        s = s.replace(old, new)
        print("patched start cell:", path)
    open(path, "w").write(s)
