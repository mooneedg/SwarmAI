"""CLI entry point for local, rendering-free training and evaluation."""
import argparse
from pathlib import Path
import uuid
from .config import TrainConfig
from .trainer import train,read_json
from .evaluation import evaluate


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--config',type=Path)
    parser.add_argument('--run-dir',type=Path)
    parser.add_argument('--resume',type=Path)
    parser.add_argument('--evaluate',type=Path)
    parser.add_argument('--episodes',type=int,default=8)
    parser.add_argument('--episode-steps',type=int,default=384)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[2]/'runs'
    output=args.run_dir or root/(('evaluation-' if args.evaluate else 'train-')+uuid.uuid4().hex[:12])
    if args.evaluate:evaluate(args.evaluate,output,args.episodes,args.episode_steps)
    else:train(TrainConfig.parse(read_json(args.config,{})) if args.config else TrainConfig(),output,args.resume)


if __name__=='__main__':main()
