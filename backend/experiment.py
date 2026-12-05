"""Headless runner: python -m backend.experiment --steps 600 --seed 42."""
import argparse
import json
from .simulation import Config, Simulation


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--steps', type=int, default=600)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--robots', type=int, default=16)
    parser.add_argument('--layout', choices=['empty','blocks','corridor','open','warehouse','maze','random'], default='blocks')
    parser.add_argument('--mode', choices=['independent','swarm','mission'], default='independent')
    parser.add_argument('--mission', choices=['none','destination','warehouse','resource','formation','search_rescue','exploration'], default='none')
    parser.add_argument('--width',type=float,default=30)
    parser.add_argument('--depth',type=float,default=24)
    parser.add_argument('--dynamic-obstacles',type=int,default=0)
    parser.add_argument('--movement-pattern',choices=['linear_x','linear_z','circle'],default='linear_x')
    parser.add_argument('--obstacle-speed',type=float,default=.4)
    parser.add_argument('--patrol-extent',type=float,default=1.5)
    parser.add_argument('--failure-after',type=float,default=0)
    parser.add_argument('--failure-robot',type=int,default=1,help='One-based robot ID')
    parser.add_argument('--packet-loss',type=float,default=0)
    parser.add_argument('--blackout-period',type=float,default=0)
    parser.add_argument('--blackout-duration',type=float,default=0)
    parser.add_argument('--coverage-goal',type=float,default=.9)
    parser.add_argument('--checkpoint',help='Optional local PPO checkpoint; requires mission mode')
    parser.add_argument('--tasks', type=int, default=8)
    parser.add_argument('--obstacles', type=int, default=8)
    parser.add_argument('--formation', choices=['line','v','circle'],default='line')
    parser.add_argument('--objective-x',type=float)
    parser.add_argument('--objective-z',type=float)
    parser.add_argument('--sensor-range', type=float, default=2)
    parser.add_argument('--communication-range', type=float, default=4)
    parser.add_argument('--separation-weight', type=float, default=1.5)
    parser.add_argument('--alignment-weight', type=float, default=1)
    parser.add_argument('--cohesion-weight', type=float, default=.5)
    args = parser.parse_args()
    if args.steps < 0:
        parser.error('steps must be nonnegative')
    if args.checkpoint and args.mode!='mission':parser.error('A learned policy requires mission mode')
    sim = Simulation(Config(robot_count=args.robots,seed=args.seed,layout=args.layout,mode=args.mode,
                            sensor_range=args.sensor_range,communication_range=args.communication_range,
                            separation_weight=args.separation_weight,alignment_weight=args.alignment_weight,
                            cohesion_weight=args.cohesion_weight,mission=args.mission,task_count=args.tasks,
                            obstacle_count=args.obstacles,formation=args.formation,
                            objective_x=args.objective_x,objective_z=args.objective_z,width=args.width,depth=args.depth,
                            dynamic_count=args.dynamic_obstacles,dynamic_pattern=args.movement_pattern,dynamic_speed=args.obstacle_speed,dynamic_amplitude=args.patrol_extent,
                            failure_after=args.failure_after,failure_robot=args.failure_robot-1,packet_loss=args.packet_loss,
                            blackout_period=args.blackout_period,blackout_duration=args.blackout_duration,coverage_goal=args.coverage_goal))
    driver=None
    if args.checkpoint:
        from .marl.model import PolicyExecutor
        driver=PolicyExecutor(args.checkpoint)
    for _ in range(args.steps):
        sim.step(driver.velocities(sim) if driver else None)
    print(json.dumps(sim.state(), indent=2))


if __name__ == '__main__':
    main()
