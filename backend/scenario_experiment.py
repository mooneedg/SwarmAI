"""Reproducible headless Phase 5 disturbance matrix, with measured outcomes."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time
from .simulation import Config,Simulation


def run(steps=1200):
    cases=[];started=time.perf_counter()
    for mission in ('search_rescue','exploration'):
        for layout in ('open','warehouse','random'):
            for robots in (2,4):
                for seed in (7,19):
                    config=Config(robot_count=robots,seed=seed,width=12,depth=12,layout=layout,mode='mission',mission=mission,task_count=3,obstacle_count=2,
                                  sensor_range=4,communication_range=8,coverage_goal=.8,dynamic_count=1,failure_after=3,failure_robot=0,
                                  packet_loss=.2,blackout_period=10,blackout_duration=2)
                    sim=Simulation(config)
                    for _ in range(steps):
                        sim.step()
                        # Assert physical invariants throughout, including disabled bodies.
                        for i,p in enumerate(sim.positions):
                            if any(sim._disc_box(p,o) for o in sim.obstacles):raise AssertionError('Robot/obstacle overlap')
                            if any(sum((p-q)**2)<(2*sim.radius-1e-8)**2 for q in sim.positions[:i]):raise AssertionError('Robot overlap')
                        if sim.missions.finished() and sim.time>=config.failure_after+.5:break
                    state=sim.state();m=state['mission']
                    row={'configuration':asdict(config),'steps':sim.steps,'success':m['success'],'coverage':m['exploration_coverage'],
                         'discovered_targets':m['discovered_targets'],'targets':m['target_count'],'completed_tasks':m['counts']['completed'],
                         'completion_time':m['completion_time'],'recovery_time':m['recovery_time'],'pending_recoveries':m['pending_recoveries'],
                         'collisions':sum(sim.collisions.values()),'replans':m['replans'],'deadlocks':m['deadlocks'],
                         'disabled_robots':state['scenario']['disabled_robots'],'dropped_messages':sim.radio.dropped,'map_shares':m['map_shares']}
                    cases.append(row)
                    print(f'{mission} {layout} robots={robots} seed={seed}: success={row["success"]} coverage={row["coverage"]:.3f}',flush=True)
    return {'steps_limit':steps,'elapsed_seconds':time.perf_counter()-started,'cases':cases,'successes':sum(c['success'] for c in cases),'total_cases':len(cases)}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--steps',type=int,default=1200);parser.add_argument('--output',type=Path,default=Path('runs/phase5-scenarios.json'))
    args=parser.parse_args()
    if not 1<=args.steps<=20000:parser.error('steps must be 1–20000')
    report=run(args.steps);args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(f'{report["successes"]}/{report["total_cases"]} successful; results: {args.output}')


if __name__=='__main__':main()
