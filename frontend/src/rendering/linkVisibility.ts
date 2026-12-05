import type { Robot } from '../types';

export type CommunicationMode='off'|'selected'|'nearby'|'all';
export const NEARBY_LIMIT=40;
export const NEARBY_DISTANCE=4;
export const NEARBY_DEGREE=3;

export class LinkSelection {
  readonly indices=new Uint16Array(3160);
  private readonly candidates=new Uint16Array(3160);
  private readonly distances=new Float64Array(3160);
  private readonly degrees=new Uint8Array(80);

  select(mode:CommunicationMode, selected:number|null, links:readonly [number,number][], robots:readonly Robot[]):number {
    if(mode==='off'||(mode==='selected'&&selected===null))return 0;
    let count=0,candidates=0;
    for(let index=0;index<links.length&&index<3160;index++){
      const [i,j]=links[index],a=robots[i],b=robots[j];
      if(!a||!b||i===j)continue;
      if(mode==='all'||(mode==='selected'&&(a.id===selected||b.id===selected)))this.indices[count++]=index;
      else if(mode==='nearby'){
        const distance=(a.x-b.x)**2+(a.z-b.z)**2;
        if(distance<=NEARBY_DISTANCE**2){this.distances[index]=distance;this.candidates[candidates++]=index;}
      }
    }
    if(mode!=='nearby')return count;
    const ranked=this.candidates.subarray(0,candidates);
    ranked.sort((a,b)=>this.distances[a]-this.distances[b]||a-b);
    this.degrees.fill(0);
    for(const index of ranked){
      const [i,j]=links[index];
      if(this.degrees[i]>=NEARBY_DEGREE||this.degrees[j]>=NEARBY_DEGREE)continue;
      this.indices[count++]=index;this.degrees[i]++;this.degrees[j]++;
      if(count===NEARBY_LIMIT)break;
    }
    return count;
  }
}
