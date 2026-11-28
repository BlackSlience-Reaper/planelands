// Exterior lights of the orbiter.  The real vehicle carried none (it landed by floodlit runway and
// its own HUD); here it gets an aircraft's set so it can be seen and flown at night:
//   position lights   red left wing tip, green right wing tip, white on the fin tip - steady
//   strobes           white double flash at both wing tips
//   beacons           red flash on top of the fuselage and under the belly
//   landing lights    on the three gear legs, lit while the gear is down: they light the runway
//                     (a real spot light for the pavement, a matching cone in the terrain shader)
//   logo lights       two small lamps at the fin root that wash the fin and the aft fuselage
// The lamps are drawn as HDR point sprites (they bloom in the composite, like the runway lights).
// Local frame as the model: X forward, Y up, Z right.
import * as THREE from 'three';

const VS = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_vertex>
attribute vec3 aColor;
attribute float aIntensity;
uniform float uPixelRatio;
varying vec3 vCol;
void main(){
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  float dist = -mv.z;
  float px = clamp(aIntensity * 700.0 / max(dist, 1.0), 2.0, 34.0) * uPixelRatio;
  gl_PointSize = aIntensity > 0.001 ? px : 0.0;
  gl_Position = projectionMatrix * mv;
  // total energy ~ constant once the sprite has shrunk to its minimum size
  float energy = aIntensity * 700.0 / max(dist, 1.0) / (px / uPixelRatio);
  vCol = aColor * 38.0 * clamp(energy, 0.1, 1.0);
  #include <logdepthbuf_vertex>
}`;
const FS = /* glsl */ `
#include <logdepthbuf_pars_fragment>
varying vec3 vCol;
void main(){
  #include <logdepthbuf_fragment>
  vec2 c = gl_PointCoord - 0.5;
  float r2 = dot(c, c) * 4.0;
  float a = exp(-r2 * 7.0) + 0.12 * exp(-r2 * 2.5);
  a *= 1.0 - smoothstep(0.7, 1.0, r2);
  if (a < 0.015) discard;
  gl_FragColor = vec4(vCol * a, 1.0);
}`;

const RED = [1.0, 0.06, 0.03], GREEN = [0.05, 1.0, 0.3], WHITE = [1.0, 0.96, 0.88];
const LAND_CD = 5200;                // landing light, candela on the beam axis (all three legs together)

export class AircraftLights {
  /** shuttle: the Shuttle model; U: shared uniforms (uLLPos / uLLDir / uLLI are driven here for the terrain) */
  constructor(shuttle, U) {
    this.shuttle = shuttle; this.U = U;
    const G = shuttle.geom, w = G.wing, vt = G.vtail, gr = G.gear;
    const tipX = 0.5 * (w.le[2][0] + w.te[1][0]);
    const tipY = -(w.z_root - (w.tip_y - w.y_root) * Math.tan(w.dihedral_deg * Math.PI / 180));
    // fuselage top / belly under the beacons: measured on the model, so they sit on the skin
    shuttle.model.updateMatrixWorld(true);
    const skin = (x, fromAbove) => {
      const rc = new THREE.Raycaster(new THREE.Vector3(x, fromAbove ? 30 : -30, 0).applyMatrix4(shuttle.model.matrixWorld),
        new THREE.Vector3(0, fromAbove ? -1 : 1, 0).transformDirection(shuttle.model.matrixWorld));
      const hit = rc.intersectObject(shuttle.model, true)[0];
      return hit ? shuttle.model.worldToLocal(hit.point.clone()).y : (fromAbove ? 3.4 : -2.4);
    };
    const top = skin(2.0, true) + 0.12, belly = skin(-1.0, false) - 0.12;
    // kind: 0 steady, 1 strobe (double flash), 2 beacon, 3 landing (gear leg, seen from ahead)
    this.lamps = [
      { p: [tipX, tipY, -w.tip_y - 0.05], c: RED, i: 1.0, kind: 0 },
      { p: [tipX, tipY, w.tip_y + 0.05], c: GREEN, i: 1.0, kind: 0 },
      { p: [vt.tip.te_x + 0.4, -vt.tip.z - 0.3, 0], c: WHITE, i: 0.9, kind: 0 },
      { p: [tipX - 0.9, tipY, -w.tip_y - 0.05], c: WHITE, i: 6.0, kind: 1 },
      { p: [tipX - 0.9, tipY, w.tip_y + 0.05], c: WHITE, i: 6.0, kind: 1 },
      { p: [2.0, top, 0], c: RED, i: 3.2, kind: 2, ph: 0 },
      { p: [-1.0, belly, 0], c: RED, i: 3.2, kind: 2, ph: 0.5 },
      { p: [gr.nose.x - 0.25, -gr.nose.z + 1.5, 0], c: WHITE, i: 9.0, kind: 3 },
      { p: [gr.main_l.x + 0.3, -gr.main_l.z + 1.5, gr.main_l.y], c: WHITE, i: 6.0, kind: 3 },
      { p: [gr.main_r.x + 0.3, -gr.main_r.z + 1.5, gr.main_r.y], c: WHITE, i: 6.0, kind: 3 },
    ];
    const n = this.lamps.length, pos = new Float32Array(n * 3), col = new Float32Array(n * 3);
    this.lamps.forEach((l, k) => { pos.set(l.p, k * 3); col.set(l.c, k * 3); });
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setAttribute('aColor', new THREE.BufferAttribute(col, 3));
    this.inten = new THREE.BufferAttribute(new Float32Array(n), 1);
    this.inten.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('aIntensity', this.inten);
    this.points = new THREE.Points(g, new THREE.ShaderMaterial({
      vertexShader: VS, fragmentShader: FS, uniforms: { uPixelRatio: { value: Math.min(window.devicePixelRatio, 2) } },
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending,
    }));
    this.points.frustumCulled = false;
    this.points.renderOrder = 11;
    shuttle.model.add(this.points);

    // landing light: one spot from the nose leg lights the pavement, the gear and the airport (standard materials)
    this.landPos = new THREE.Vector3(gr.nose.x - 0.25, -gr.nose.z + 1.5, 0);
    this.landDir = new THREE.Vector3(1, -0.13, 0).normalize();           // ~7.5 deg below the body axis
    this.spot = new THREE.SpotLight(0xfff4e0, 0, 0, 0.42, 0.6, 2);
    this.spot.position.copy(this.landPos);
    this.spot.target.position.copy(this.landPos).addScaledVector(this.landDir, 50);
    // on the group, not the model: the model is hidden in the flight-deck view and would take the beam with it
    shuttle.group.add(this.spot, this.spot.target);
    // logo lights: short-range lamps on the aft fuselage shoulders, washing the fin and the pods
    this.logo = [-1, 1].map((s) => {
      const l = new THREE.PointLight(0xfff0dc, 0, 16, 2);
      l.position.set(vt.root.le_x - 1.5, -vt.root.z + 1.2, s * 2.6);
      shuttle.model.add(l);
      return l;
    });
    this._v = new THREE.Vector3(); this._q = new THREE.Quaternion();
  }

  /** t: seconds; gearPos 0..1; night 0..1; camera: for the landing lamps' forward beam; on: false in the flight deck */
  update(t, { gearPos = 0, night = 0, camera = null, on = true } = {}) {
    const m = this.shuttle.model, a = this.inten.array;
    // which side of the nose the camera is on: the landing lamps only glare when seen from ahead
    let ahead = 0;
    if (camera) {
      this._v.copy(camera.position); m.worldToLocal(this._v).sub(this.landPos).normalize();
      ahead = THREE.MathUtils.smoothstep(this._v.dot(this.landDir), 0.1, 0.75);
    }
    const land = THREE.MathUtils.smoothstep(gearPos, 0.6, 1.0);
    const ph = t % 1.3;
    const strobe = (ph < 0.06 || (ph > 0.16 && ph < 0.22)) ? 1 : 0;
    this.lamps.forEach((l, k) => {
      let v = l.i;
      if (l.kind === 1) v *= strobe;
      else if (l.kind === 2) { const b = (t + l.ph) % 1.0; v *= b < 0.14 ? 1 - b / 0.14 * 0.5 : 0; }
      else if (l.kind === 3) v *= land * ahead;
      a[k] = on ? v : 0;
    });
    this.inten.needsUpdate = true;
    this.points.visible = on;
    // the beam itself stays on in the flight deck view: it is what lights the runway ahead
    this.spot.intensity = LAND_CD * land;
    for (const l of this.logo) l.intensity = on ? 30 * (0.25 + 0.75 * night) : 0;
    // the same beam for the terrain shader (its own lighting model, not three's lights)
    const U = this.U;
    if (U.uLLI) {
      U.uLLI.value = LAND_CD * land;
      if (land > 0) {
        m.localToWorld(U.uLLPos.value.copy(this.landPos));
        U.uLLDir.value.copy(this.landDir).applyQuaternion(m.getWorldQuaternion(this._q)).normalize();
      }
    }
  }
}
