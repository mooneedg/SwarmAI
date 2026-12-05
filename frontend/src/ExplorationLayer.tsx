import { useEffect,useLayoutEffect,useMemo,useRef } from 'react';
import { InstancedMesh,Matrix4,MeshBasicMaterial,PlaneGeometry,Quaternion,Vector3 } from 'three';
import type { State } from './types';

/** One reused instance buffer. The observer overlay never supplies robot inputs. */
export function ExplorationLayer({state}:{state:State}){
  const cells=state.mission?.explored_cells??[],nx=Math.floor(state.config.width/.5),nz=Math.floor(state.config.depth/.5);
  const mesh=useRef<InstancedMesh>(null);
  const assets=useMemo(()=>({geometry:new PlaneGeometry(.49,.49),material:new MeshBasicMaterial({color:'#08131f',transparent:true,opacity:.68,depthWrite:false})}),[]);
  useEffect(()=>()=>{assets.geometry.dispose();assets.material.dispose();},[assets]);
  useLayoutEffect(()=>{
    if(!mesh.current)return;
    const known=new Set(cells.map(([x,z])=>x*nz+z)),matrix=new Matrix4(),position=new Vector3(),q=new Quaternion().setFromAxisAngle(new Vector3(1,0,0),-Math.PI/2),scale=new Vector3(1,1,1);
    let count=0;
    for(let x=1;x<nx-1;x++)for(let z=1;z<nz-1;z++)if(!known.has(x*nz+z)){
      position.set((x+.5)*.5-state.config.width/2,.018,(z+.5)*.5-state.config.depth/2);
      mesh.current.setMatrixAt(count++,matrix.compose(position,q,scale));
    }
    mesh.current.count=count;mesh.current.instanceMatrix.needsUpdate=true;
  },[state.revision,cells.length,nx,nz]);
  return <instancedMesh ref={mesh} args={[assets.geometry,assets.material,nx*nz]} frustumCulled={false} raycast={()=>{}}/>;
}
