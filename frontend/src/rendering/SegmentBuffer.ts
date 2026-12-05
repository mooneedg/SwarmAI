import { BufferAttribute,BufferGeometry,DynamicDrawUsage } from 'three';

/** One owned geometry. Buffers grow geometrically, never once per state message. */
export class SegmentBuffer {
  readonly geometry=new BufferGeometry();
  positions=new Float32Array(0);
  private attribute:BufferAttribute|null=null;
  capacity=0;

  ensure(segments:number):void {
    if(segments<=this.capacity)return;
    const capacity=Math.max(16,2**Math.ceil(Math.log2(segments)));
    if(this.attribute)this.geometry.dispose();
    this.positions=new Float32Array(capacity*6);
    this.attribute=new BufferAttribute(this.positions,3).setUsage(DynamicDrawUsage);
    this.geometry.setAttribute('position',this.attribute);
    this.capacity=capacity;
  }

  commit(segments:number):void {
    this.geometry.setDrawRange(0,segments*2);
    if(segments&&this.attribute){
      this.attribute.clearUpdateRanges();this.attribute.addUpdateRange(0,segments*6);
      this.attribute.needsUpdate=true;
    }
  }

  dispose():void {this.geometry.dispose();}
}
