// Rendering helpers for CAD meshes (browser only: uses three.js).

import { toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';

/**
 * STL meshes carry one normal per triangle, which makes curved surfaces look faceted. Average the
 * normals of neighbouring triangles (smooth, Gouraud-like shading) except across edges sharper
 * than `creaseDeg`, so balls and cylinders look round while box edges and grooves stay crisp.
 */
export function smoothNormals(geometry, creaseDeg = 30) {
  return toCreasedNormals(geometry, creaseDeg * Math.PI / 180);
}
