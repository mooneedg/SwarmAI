"""Clipped PPO with termination-aware, time-limit-bootstrapped GAE."""
import numpy as np
import torch


def gae(rewards,values,next_values,terminated,ended,gamma,lam):
    advantage=np.zeros_like(rewards);carry=np.zeros_like(rewards[0])
    for index in reversed(range(len(rewards))):
        delta=rewards[index]+gamma*next_values[index]*(1-terminated[index])-values[index]
        carry=delta+gamma*lam*(1-ended[index])*carry
        advantage[index]=carry
    return advantage,advantage+values


def update(model,optimizer,batch,config,control=None):
    device=next(model.parameters()).device
    local=torch.from_numpy(batch['local']).to(device);central=torch.from_numpy(batch['central']).to(device)
    actions=torch.from_numpy(batch['actions']).long().to(device);old_log=torch.from_numpy(batch['log_probs']).to(device);old_values=torch.from_numpy(batch['values']).to(device)
    returns=torch.from_numpy(batch['returns']).to(device);advantages=torch.from_numpy(batch['advantages']).to(device)
    advantages=(advantages-advantages.mean())/(advantages.std(unbiased=False)+1e-8)
    losses=[];stop=False
    for _ in range(config.epochs):
        order=torch.randperm(len(local),device=device)
        for indices in order.split(config.minibatch_size):
            if control:control()
            distribution=model.distribution(local[indices]);log_prob=distribution.log_prob(actions[indices]);entropy=distribution.entropy().mean()
            difference=log_prob-old_log[indices];ratio=difference.exp()
            policy_loss=-torch.minimum(ratio*advantages[indices],ratio.clamp(1-config.clip_epsilon,1+config.clip_epsilon)*advantages[indices]).mean()
            value=model.value(central[indices]);clipped=old_values[indices]+(value-old_values[indices]).clamp(-config.clip_epsilon,config.clip_epsilon)
            value_loss=.5*torch.maximum((value-returns[indices]).square(),(clipped-returns[indices]).square()).mean()
            loss=policy_loss+config.value_coef*value_loss-config.entropy_coef*entropy
            if not torch.isfinite(loss):raise RuntimeError('Non-finite PPO loss; run stopped')
            optimizer.zero_grad();loss.backward();gradient=torch.nn.utils.clip_grad_norm_(model.parameters(),config.max_grad_norm,error_if_nonfinite=True);optimizer.step()
            with torch.no_grad():
                kl=((ratio-1)-difference).mean();clip_fraction=((ratio-1).abs()>config.clip_epsilon).float().mean()
            losses.append([policy_loss.item(),value_loss.item(),entropy.item(),kl.item(),clip_fraction.item(),float(gradient)])
            if kl>1.5*config.target_kl:stop=True;break
        if stop:break
    means=np.mean(losses,axis=0)
    return dict(zip(('policy_loss','value_loss','entropy','approx_kl','clip_fraction','gradient_norm'),map(float,means)))
