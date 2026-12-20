import * as THREE from 'three';
export interface OccupancyGridRenderer {
  updateGrid(grid: Float32Array,width: number,height: number,originX: number,originY: number,resX?: number,resY?: number): void;
  setVisible(visible: boolean): void;
  clear(): void;
  dispose(): void;
}
export function createOccupancyGridRenderer(scene: THREE.Scene): OccupancyGridRenderer {
  let mesh: THREE.InstancedMesh | null=null;
  let visible=true;
  const matrix=new THREE.Matrix4(),color=new THREE.Color();
  function clear() {
    if (!mesh) return;
    mesh.removeFromParent(); mesh.geometry.dispose(); (mesh.material as THREE.Material).dispose(); mesh.dispose(); mesh=null;
  }
  function updateGrid(grid: Float32Array,width: number,height: number,originX: number,originY: number,resX=0.1,resY=0.1) {
    if (![width,height,originX,originY,resX,resY].every(Number.isFinite) || !Number.isInteger(width) || !Number.isInteger(height) ||
      width<0 || height<0 || resX<=0 || resY<=0 || width*height>grid.length) throw new RangeError('Invalid occupancy grid');
    const cells: number[]=[];
    for (let i=0;i<width*height;i++) if (Number.isFinite(grid[i]) && grid[i]>=0.01) cells.push(i);
    if (cells.length===0) { if (mesh) mesh.count=0; return; }
    if (!mesh || mesh.instanceMatrix.count<cells.length) {
      clear();
      mesh=new THREE.InstancedMesh(new THREE.PlaneGeometry(1,1),
        new THREE.MeshBasicMaterial({transparent:true,opacity:0.25,side:THREE.DoubleSide,depthWrite:false}),cells.length);
      mesh.name='occupancy-grid'; mesh.visible=visible; scene.add(mesh);
    }
    mesh.count=cells.length;
    cells.forEach((idx,i)=>{
      matrix.makeScale(resX*0.9,resY*0.9,1);
      matrix.setPosition(originX+(idx%width+0.5)*resX,originY+(Math.floor(idx/width)+0.5)*resY,0.005);
      mesh!.setMatrixAt(i,matrix); mesh!.setColorAt(i,color.setHex(grid[idx]>0.5?0xff4444:0x44ff44));
    });
    mesh.instanceMatrix.needsUpdate=true;
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate=true;
    mesh.computeBoundingSphere();
  }
  return {updateGrid,clear,setVisible(value: boolean) {visible=value;if(mesh)mesh.visible=value;},dispose:clear};
}
