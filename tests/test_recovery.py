from backend.simulation import Config,Simulation


def test_dense_circle_formation_finishes_with_local_recovery():
    sim=Simulation(Config(robot_count=10,width=12,depth=12,layout='open',mission='formation',mode='mission',
                          formation='circle',sensor_range=10,communication_range=15,task_count=3))
    for _ in range(6000):
        sim.step()
        if sim.state()['mission']['success']:break
    assert sim.state()['mission']['success']
