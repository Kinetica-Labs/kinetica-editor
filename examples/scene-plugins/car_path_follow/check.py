"""Replay the saved car against native physics, measuring ground truth outside its controller."""
import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace

from kinetica.core import Core
from plugin import Car


def verify(scene_path, laps, powered):
    core = Core()
    try:
        core.call("scene_open", file=str(scene_path))
        assert core.call("assembly_check")["clean"]
        # Only the on-play installation lookup uses this adapter. Live feedback is a sensor packet.
        class Editor:
            def __getattr__(self, name):
                return lambda **args: core.call(name, **args)
        scene = SimpleNamespace(ed=Editor())
        objects = core.call("scene_list")["objects"]
        owner = next(o["id"] for o in objects if o["name"] == "Шасси")
        fields = next(row for row in core.call("scene_get", id=owner)["lines"]
                      if row[:2] == ["component", "car_path_follow.path_follower"])
        car = Car.from_scene(scene, owner, dict(zip(fields[2::2], fields[3::2])))
        state = core.call("sim_step", frames=1)
        dt = state["time"]
        first_goal = state["goals"][str(car.goal)]["position"]
        samples = []
        longest_ref_offset = 0.0
        last_lobe = None
        crossings = 0
        reference_range = 0.0
        previous = first_goal
        horizon = 180.0 * laps if powered else 4.0
        while state["time"] < horizon:
            reference = state["goals"][str(car.goal)]
            # Strip device truth which sim_state exposes to an evaluator. sensor_read is the robot's public packet.
            sensors = {v["id"]: v for v in core.call("sensor_read")["sensors"]}
            if powered:
                commands = car.step(dt, sensors, reference)
                core.call("robot_command", commands=commands)
            frame = next(v for v in state["shapes"] if v["id"] == owner)
            pos = frame["position"]
            goal = reference["position"]
            reference_range += math.hypot(goal[0]-previous[0], goal[2]-previous[2])
            previous = goal
            offset = math.hypot(goal[0]-first_goal[0], goal[2]-first_goal[2])
            longest_ref_offset = max(longest_ref_offset, offset)
            err = math.hypot(pos[0]-goal[0], pos[2]-goal[2])
            odom_err = math.hypot(pos[0]-car.x, pos[2]-car.z)
            samples.append((state["time"], pos[0], pos[2], goal[0], goal[2], err,
                            car.x, car.z, odom_err, frame["rotation"][1], car.yaw))
            # The figure eight crosses the start twice per circuit. Require a completed lobe before counting.
            if offset > 1:
                last_lobe = True
            elif offset < .012 and last_lobe:
                crossings += 1
                last_lobe = False
                if powered and crossings == 2*laps:break
            last_time = state["time"]
            state = core.call("sim_step", frames=1)
            dt = state["time"] - last_time
        tracked = [s for s in samples if s[0] >= 4.0] if powered else samples
        assert tracked
        errors = [s[5] for s in tracked]
        odometry = [s[8] for s in tracked]
        travel = sum(math.hypot(b[1]-a[1], b[2]-a[2]) for a,b in zip(samples,samples[1:]))
        result = dict(powered=powered, crossings=crossings, seconds=samples[-1][0], reference_m=reference_range,
                      travel_m=travel, max_goal_excursion_m=longest_ref_offset,
                      rms_target_m=math.sqrt(sum(x*x for x in errors)/len(errors)), max_target_m=max(errors),
                      max_odometry_m=max(odometry), return_m=math.hypot(samples[-1][1],samples[-1][2]))
        return result, samples
    finally:
        core.close()


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene",type=Path,default=Path(__file__).resolve().parents[2]/"scenes/Машинка — за кубом по восьмёрке.kscene")
    parser.add_argument("--laps",type=int,default=2)
    parser.add_argument("--json",type=Path)
    args=parser.parse_args()
    if args.laps<1:parser.error("--laps must be positive")
    baseline,_=verify(args.scene,1,False)
    result,samples=verify(args.scene,args.laps,True)
    print(json.dumps(dict(unpowered=baseline,powered=result),indent=2),flush=True)
    if args.json:
        args.json.write_text(json.dumps(dict(unpowered=baseline,powered=result,samples=samples))+"\n")
    assert baseline["max_goal_excursion_m"]>1.0 and baseline["travel_m"]<.03
    assert result["crossings"]==2*args.laps
    assert result["travel_m"]>.9*result["reference_m"]
    assert result["rms_target_m"]<.18 and result["max_target_m"]<.38
