"""Repeatable local simulation CPU and Python-allocation probe."""
import argparse,cProfile,gc,json,pstats,time,tracemalloc
from pathlib import Path
from .simulation import Config,Simulation


def measure(steps=300):
    config=Config(robot_count=16,seed=903,width=24,depth=24,layout='warehouse',obstacle_count=8,
                  mode='mission',mission='destination',task_count=8,sensor_range=4,communication_range=8)
    gc.collect();tracemalloc.start();profile=cProfile.Profile();cpu=time.process_time();wall=time.perf_counter()
    sim=Simulation(config);profile.enable()
    for _ in range(steps):sim.step()
    profile.disable();cpu=time.process_time()-cpu;wall=time.perf_counter()-wall
    current,peak=tracemalloc.get_traced_memory();tracemalloc.stop()
    top=pstats.Stats(profile).sort_stats('cumtime').stats
    hotspots=sorted(((key[2],value[3]) for key,value in top.items()),key=lambda x:-x[1])[:12]
    return {'steps':steps,'cpu_seconds':cpu,'wall_seconds':wall,'sim_steps_per_cpu_second':steps/cpu,
            'python_peak_bytes':peak,'python_current_bytes':current,'collisions':sim.collisions,'hotspots':hotspots}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--steps',type=int,default=300);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();result=measure(args.steps);args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
