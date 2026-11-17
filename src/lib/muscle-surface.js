import * as THREE from 'three';

/** Shared, seamless tissue maps. UV v follows each muscle's origin-to-insertion path. */
export function createMuscleSurface(maxAnisotropy = 1) {
  const size = 512, count = size * size, tau = Math.PI * 2;
  const height = new Float32Array(count);
  const color = new Uint8Array(count * 4);
  const normal = new Uint8Array(count * 4);
  const roughness = new Uint8Array(count * 4);
  const wave = phase => Math.sin(tau * phase);

  // Integer frequencies keep both axes tileable; no random changes on remount.
  for (let y = 0; y < size; y++) {
    const v = y / size;
    for (let x = 0; x < size; x++) {
      const u = x / size, i = y * size + x, p = i * 4;
      const flow = u + .003 * wave(2 * v + 3 * u) + .0012 * wave(5 * v - 7 * u);
      const bundle = .5 + .5 * wave(24 * flow + .12 * wave(v + 5 * u));
      const fiber = .5 + .5 * wave(96 * flow + .18 * wave(3 * v + 11 * u));
      const grain = wave(173 * u + 37 * v) * wave(113 * v - 19 * u);
      const mottling = wave(5 * u + 2 * v) * wave(3 * u - 4 * v);
      const cross = wave(118 * v + 2 * wave(7 * u));
      height[i] = .55 * fiber + .29 * bundle + .045 * grain + .025 * cross;
      const albedo = 224 + 13 * bundle + 8 * fiber + 5 * mottling + 2 * grain;
      color[p] = color[p + 1] = color[p + 2] = albedo;
      color[p + 3] = 255;
      const r = 202 + 23 * (1 - bundle) + 10 * grain;
      roughness[p] = roughness[p + 1] = roughness[p + 2] = r;
      roughness[p + 3] = 255;
    }
  }

  // Tangent-space normals retain fine relief without the deep grooves of a bump map.
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const p = (y * size + x) * 4;
      const dx = height[y * size + (x + 1) % size] - height[y * size + (x + size - 1) % size];
      const dy = height[((y + 1) % size) * size + x] - height[((y + size - 1) % size) * size + x];
      const nx = -dx * 1.6, ny = -dy * 1.6, length = Math.hypot(nx, ny, 1);
      normal[p] = (nx / length * .5 + .5) * 255;
      normal[p + 1] = (ny / length * .5 + .5) * 255;
      normal[p + 2] = (1 / length * .5 + .5) * 255;
      normal[p + 3] = 255;
    }
  }

  const texture = (pixels, colorSpace = THREE.NoColorSpace) => {
    const map = new THREE.DataTexture(pixels, size, size);
    map.colorSpace = colorSpace;
    map.wrapS = map.wrapT = THREE.RepeatWrapping;
    map.magFilter = THREE.LinearFilter;
    map.minFilter = THREE.LinearMipmapLinearFilter;
    map.generateMipmaps = true;
    map.anisotropy = Math.min(8, maxAnisotropy);
    map.needsUpdate = true;
    return map;
  };
  return {
    map: texture(color, THREE.SRGBColorSpace),
    normalMap: texture(normal),
    roughnessMap: texture(roughness),
  };
}

/** UV seams duplicate positions; average their animated normals to hide the join. */
export function smoothMuscleSeam(geometry, radialSegments, vertexCount = geometry.getAttribute('normal').count) {
  const normals = geometry.getAttribute('normal');
  const stride = radialSegments + 1;
  for (let a = 0; a + radialSegments < vertexCount; a += stride) {
    const b = a + radialSegments;
    const x = normals.getX(a) + normals.getX(b);
    const y = normals.getY(a) + normals.getY(b);
    const z = normals.getZ(a) + normals.getZ(b);
    const length = Math.hypot(x, y, z) || 1;
    normals.setXYZ(a, x / length, y / length, z / length);
    normals.setXYZ(b, x / length, y / length, z / length);
  }
  normals.needsUpdate = true;
}
