// three.js rendering of Sunram 2 from its CAD meshes (models/sunram2/*.stl). Each mesh is stored in
// its body frame: the stand in the base frame; ball motor k and rack k in a frame at the leg's base /
// holder joint with +z along the leg; holder and needle in the holder frame. Simple placeholder shapes
// are shown until the meshes have loaded.

import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { sub, normalize, scale, dot, cross, mulMV, poseToMatrix4Array } from '../core/la.js';

// Colours of the real robot: white stand on a green base, white ball motors and nylon racks, a
// translucent amber resin needle holder (including the rings round its compound balls), steel needle.
const COLORS = {
  stand: 0xf3f0e6, green: 0x58c23a, ball: 0xf4f3ee, rack: 0xfbfbf7, resin: 0xe8d9a2, needle: 0x9aa0a6,
  error: 0xe0453a, notch: 0xff9a2e,
};
const STAND_GREEN_BELOW = 47; // mm above the floor: the stand is green below this height

const mat = (color, opts = {}) => new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.02, ...opts });

/**
 * A material whose colour switches to `other` where `condition` (GLSL, in terms of the mesh's
 * local `vPos`) holds; elsewhere it uses its own (changeable) colour.
 */
function twoTone(color, other, condition) {
  const m = mat(color);
  // The hook's source is the same for every two-tone material, so give each variant its own program.
  m.customProgramCacheKey = () => `twoTone:${other}:${condition}`;
  m.onBeforeCompile = (shader) => {
    shader.uniforms.otherColor = { value: new THREE.Color(other) };
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vPos;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvPos = position;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying vec3 vPos;\nuniform vec3 otherColor;')
      .replace('vec4 diffuseColor = vec4( diffuse, opacity );', `vec4 diffuseColor = vec4( (${condition}) ? otherColor : diffuse, opacity );`);
  };
  return m;
}

function setPose(obj, T) {
  obj.matrixAutoUpdate = false;
  obj.matrix.fromArray(poseToMatrix4Array(T));
  obj.matrixWorldNeedsUpdate = true;
}

export class Sunram2Visual {
  constructor(robot) {
    this.robot = robot;
    const v = robot.cfg.visual;
    this.root = new THREE.Group();
    this.root.name = `${robot.cfg.name} base frame`;
    this.bodyNames = []; // CAD parts are built in; the "load part" panel does not apply
    this.groups = {};
    const body = (name, parent = this.root) => {
      const g = new THREE.Group();
      g.name = name;
      parent.add(g);
      this.groups[name] = g;
      return g;
    };
    this.legMats = [];
    body('base');
    for (let k = 1; k <= 5; k++) {
      body(`motor${k}`);
      body(`rack${k}`);
      this.legMats.push({ ball: mat(COLORS.ball), rack: mat(COLORS.rack) });
    }
    // Resin rings of racks 1-4 round the compound balls: stored separately, moved with their rack.
    this.resin = mat(COLORS.resin, { transparent: true, opacity: 0.88, roughness: 0.35 });
    this.ringMeshes = [1, 2, 3, 4].map((k) => `ring${k}`);
    const holder = body('holder');
    const needle = body('needle', holder);
    this.needleGroup = needle;

    // Placeholders until the STL files arrive.
    this.placeholders = [];
    const ph = (g, mesh) => { g.add(mesh); this.placeholders.push(mesh); };
    for (let k = 0; k < 5; k++) {
      ph(this.groups[`motor${k + 1}`], new THREE.Mesh(new THREE.SphereGeometry(22.5, 24, 16), this.legMats[k].ball));
      const bar = new THREE.Mesh(new THREE.BoxGeometry(4, 12, 100), this.legMats[k].rack);
      bar.position.z = -56;
      ph(this.groups[`rack${k + 1}`], bar);
    }
    const tube = new THREE.Mesh(new THREE.CylinderGeometry(6, 6, 60, 20), mat(COLORS.resin));
    tube.rotation.z = -Math.PI / 2;
    tube.position.x = -20;
    ph(holder, tube);

    // Needle notch (shown after firing) and the stylet advance, in the holder frame.
    const b = robot.cfg.biopsy, tipX = robot.needle.origin[0];
    this.notch = new THREE.Mesh(new THREE.CylinderGeometry(b.diameter / 2 + 0.3, b.diameter / 2 + 0.3, b.notchLength, 12), mat(COLORS.notch, { emissive: 0x552200 }));
    this.notch.rotation.z = -Math.PI / 2;
    this.notchX0 = tipX - b.tipLength - b.notchLength / 2;
    this.notch.position.x = this.notchX0;
    this.notch.visible = false;
    needle.add(this.notch);

    this.ready = this.loadMeshes(v.meshes);
  }

  async loadMeshes(dir) {
    const loader = new STLLoader();
    const colorFor = (name) => (name === 'base' ? twoTone(COLORS.stand, COLORS.green, `vPos.z < ${STAND_GREEN_BELOW.toFixed(1)}`)
      : name.startsWith('motor') ? this.legMats[Number(name.slice(5)) - 1].ball
        : name.startsWith('ring') ? this.resin
        : name.startsWith('rack') ? this.legMats[Number(name.slice(4)) - 1].rack
          : name === 'needle' ? mat(COLORS.needle, { metalness: 0.7, roughness: 0.3 })
            : this.resin);
    const names = [...Object.keys(this.groups), ...this.ringMeshes];
    await Promise.all(names.map(async (name) => {
      try {
        const geom = await loader.loadAsync(`${dir}${name}.stl`);
        geom.computeVertexNormals();
        const group = this.groups[name] || this.groups[name.replace('ring', 'rack')];
        group.add(new THREE.Mesh(geom, colorFor(name)));
      } catch (e) {
        console.warn(`Sunram 2 mesh ${name} not loaded`, e);
      }
    }));
    for (const m of this.placeholders) m.parent?.remove(m);
  }

  /** Frame of leg k: origin chosen by the caller, +z along the leg, +x towards `ref` (base x, or the hinge axis for rack 5). */
  legFrame(u, ref) {
    let x = sub(ref, scale(u, dot(ref, u)));
    x = normalize(x);
    const y = cross(u, x);
    return [[x[0], y[0], u[0]], [x[1], y[1], u[1]], [x[2], y[2], u[2]]];
  }

  update(state) {
    const r = this.robot;
    const P = r.holderPoints(state.platform);
    const hinge = mulMV(state.platform.R, r.cfg.hingeAxis);
    const bad = new Set((state.violations || []).map((v) => v.leg));
    P.forEach((Pk, k) => {
      const u = normalize(sub(Pk, r.b[k]));
      const R = this.legFrame(u, k === 4 ? hinge : [1, 0, 0]);
      setPose(this.groups[`motor${k + 1}`], { p: r.b[k], R });
      setPose(this.groups[`rack${k + 1}`], { p: Pk, R });
      this.legMats[k].ball.color.setHex(bad.has(k) ? COLORS.error : COLORS.ball);
      this.legMats[k].rack.color.setHex(bad.has(k) ? COLORS.error : COLORS.rack);
    });
    setPose(this.groups.holder, state.platform);
  }

  /** Biopsy firing: the needle advances by `offset` mm in the holder. */
  setFire(offset, showNotch) {
    this.needleGroup.position.x = offset;
    this.notch.visible = showNotch;
  }
}
