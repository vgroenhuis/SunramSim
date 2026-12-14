// three.js rendering of a robot from CAD meshes (Sunram 2, 3, 4). Each STL file in cfg.visual.meshes
// is stored in the frame of the body it rides on, as given by robot.bodyPoses(platform, q) and
// written by tools/export_*_meshes.py: `base` in the robot base frame, the moving bodies in their
// own frames, the needle in the holder frame. Parts of motors/racks named "...K" glow red when leg
// or joint K is at a limit. Simple placeholder shapes are shown until the meshes have loaded.

import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { smoothNormals } from './meshUtils.js';
import { poseToMatrix4Array } from '../core/la.js';

const ERROR_GLOW = 0x7a1010;

function setPose(obj, T) {
  obj.matrixAutoUpdate = false;
  obj.matrix.fromArray(poseToMatrix4Array(T));
  obj.matrixWorldNeedsUpdate = true;
}

/**
 * Material from a part's style: { color, metalness?, roughness?, emissive?, below?: { z, color } }. Parts are
 * opaque; the app makes the whole robot see-through on request.
 * `below` paints the part in a second colour where its local z is under the given height.
 */
function makeMaterial(style) {
  const m = new THREE.MeshStandardMaterial({
    color: style.color,
    roughness: style.roughness ?? 0.55,
    metalness: style.metalness ?? 0.02,
    emissive: style.emissive ?? 0x000000,
  });
  if (style.below) {
    const { z, color } = style.below;
    m.customProgramCacheKey = () => `below:${z}:${color}`;
    m.onBeforeCompile = (shader) => {
      shader.uniforms.otherColor = { value: new THREE.Color(color) };
      shader.vertexShader = shader.vertexShader
        .replace('#include <common>', '#include <common>\nvarying vec3 vPos;')
        .replace('#include <begin_vertex>', '#include <begin_vertex>\nvPos = position;');
      shader.fragmentShader = shader.fragmentShader
        .replace('#include <common>', '#include <common>\nvarying vec3 vPos;\nuniform vec3 otherColor;')
        .replace('vec4 diffuseColor = vec4( diffuse, opacity );', `vec4 diffuseColor = vec4( vPos.z < ${Number(z).toFixed(2)} ? otherColor : diffuse, opacity );`);
    };
  }
  return m;
}

export class MeshRobotVisual {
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
    // The base's mesh is in the CAD frame; the robot base frame may sit elsewhere (cfg.baseOrigin).
    body('base').position.set(...(robot.baseOrigin || [0, 0, 0]).map((v) => -v));
    for (const name of Object.keys(robot.bodyPoses(robot.homePlatform, robot.homeJoints()))) if (name !== 'holder') body(name);
    const holder = body('holder');
    this.needleGroup = body('needle', holder);
    // Outer needle of a two-stage biopsy gun (moves separately from the inner needle when firing).
    this.outerGroup = body('outerNeedle', holder);

    // Materials per part; leg parts are listed per leg so that a leg at a limit can glow red.
    this.legMaterials = Array.from({ length: robot.joints.length }, () => []);
    this.parts = v.parts.map((part) => {
      const material = makeMaterial(part.style);
      material.userData.emissive0 = material.emissive.getHex();
      const leg = /(?:motor|rack|ring)(\d)$/.exec(part.file);
      if (leg) this.legMaterials[Number(leg[1]) - 1].push(material);
      return { ...part, material };
    });

    // Placeholders until the STL files arrive.
    this.placeholders = [];
    const ph = (g, mesh) => { g.add(mesh); this.placeholders.push(mesh); };
    const grey = new THREE.MeshStandardMaterial({ color: 0xb8bcc2 });
    for (let k = 1; this.groups[`motor${k}`]; k++) {
      ph(this.groups[`motor${k}`], new THREE.Mesh(new THREE.SphereGeometry(20, 20, 12), grey));
      const bar = new THREE.Mesh(new THREE.BoxGeometry(4, 12, 100), grey);
      bar.position.z = -56;
      ph(this.groups[`rack${k}`], bar);
    }

    // Needle notch (shown after firing), in the holder frame.
    const b = robot.cfg.biopsy, [tipX, tipY, tipZ] = robot.needle.origin;
    if (b.notchLength) {
      this.notch = new THREE.Mesh(new THREE.CylinderGeometry(b.diameter / 2 + 0.3, b.diameter / 2 + 0.3, b.notchLength, 12),
        new THREE.MeshStandardMaterial({ color: 0xff9a2e, emissive: 0x552200 }));
      this.notch.rotation.z = -Math.PI / 2;
      this.notch.position.set(tipX - b.tipLength - b.notchLength / 2, tipY, tipZ);
      this.notch.visible = false;
      this.needleGroup.add(this.notch);
    }

    this.ready = this.loadMeshes(v.meshes);
  }

  async loadMeshes(dir) {
    const loader = new STLLoader();
    await Promise.all(this.parts.map(async (part) => {
      try {
        const geom = smoothNormals(await loader.loadAsync(`${dir}${part.file}.stl`));
        part.mesh = new THREE.Mesh(geom, part.material);
        if (part.endEffector) part.mesh.visible = part.endEffector === this.endEffector;
        this.groups[part.body].add(part.mesh);
      } catch (e) {
        console.warn(`${this.robot.cfg.name} mesh ${part.file} not loaded`, e);
      }
    }));
    for (const m of this.placeholders) m.parent?.remove(m);
  }

  update(state) {
    for (const [name, T] of Object.entries(this.robot.bodyPoses(state.platform, state.q))) setPose(this.groups[name], T);
    const bad = new Set((state.violations || []).map((v) => v.leg));
    this.legMaterials.forEach((mats, k) => mats.forEach((m) => m.emissive.setHex(bad.has(k) ? ERROR_GLOW : m.userData.emissive0)));
  }

  /** Show the parts of end-effector `id` (parts tagged with `endEffector: id`), or none for null. */
  setEndEffector(id) {
    this.endEffector = id || null;
    for (const part of this.parts) if (part.endEffector && part.mesh) part.mesh.visible = part.endEffector === this.endEffector;
    this.needleGroup.visible = !!this.endEffector;
    this.outerGroup.visible = !!this.endEffector;
  }

  /** Biopsy firing: the (inner) needle advances by `offset` mm in the holder, the outer needle by `outerOffset`. */
  setFire(offset, showNotch, outerOffset = offset) {
    this.needleGroup.position.x = offset;
    this.outerGroup.position.x = outerOffset;
    if (this.notch) this.notch.visible = showNotch;
  }
}
