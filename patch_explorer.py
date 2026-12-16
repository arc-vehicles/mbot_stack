"""Patches the MBot team's frontier explorers for this stack (the image's build runs it):
- /map, /navigate_to_pose relative (they resolve in the robot's namespace);
- the result callback read nav2's GetResult response wrongly on Jazzy (status = the result message's 'result' field,
  never 1): every goal logged as failed though bt_navigator reported 'Goal succeeded'. Now the response's status
  against action_msgs GoalStatus.STATUS_SUCCEEDED (4). Both branches explore on, as theirs."""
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
    open(path, "w").write(s)
