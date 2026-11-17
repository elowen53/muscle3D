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

/** Area-weighted normals for the indexed, packed Float32 meshes we deform.
 * Work directly on existing buffers instead of allocating vectors or dispatching
 * BufferAttribute accessors for every corner of every triangle each frame. */
export function updateDeformedNormals(geometry) {
  const positions = geometry.attributes.position.array;
  const attribute = geometry.attributes.normal, normals = attribute.array;
  const indices = geometry.index.array;
  normals.fill(0);
  for (let i = 0; i < indices.length; i += 3) {
    const a = indices[i] * 3, b = indices[i + 1] * 3, c = indices[i + 2] * 3;
    const cbx = positions[c] - positions[b], cby = positions[c + 1] - positions[b + 1], cbz = positions[c + 2] - positions[b + 2];
    const abx = positions[a] - positions[b], aby = positions[a + 1] - positions[b + 1], abz = positions[a + 2] - positions[b + 2];
    const x = cby * abz - cbz * aby, y = cbz * abx - cbx * abz, z = cbx * aby - cby * abx;
    normals[a] += x; normals[a + 1] += y; normals[a + 2] += z;
    normals[b] += x; normals[b + 1] += y; normals[b + 2] += z;
    normals[c] += x; normals[c + 1] += y; normals[c + 2] += z;
  }
  for (let i = 0; i < normals.length; i += 3) {
    const x = normals[i], y = normals[i + 1], z = normals[i + 2];
    const inverseLength = 1 / (Math.sqrt(x * x + y * y + z * z) || 1);
    normals[i] = x * inverseLength; normals[i + 1] = y * inverseLength; normals[i + 2] = z * inverseLength;
  }
  attribute.needsUpdate = true;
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
