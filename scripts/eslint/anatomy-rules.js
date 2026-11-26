function memberName(node) {
  if (node?.type !== 'MemberExpression') return undefined
  if (!node.computed) return node.property.name
  if (node.property.type === 'Literal') return node.property.value
}

function propertyKeyName(node) {
  if (!node) return undefined
  if (!node.computed && node.key?.type === 'Identifier') return node.key.name
  if (node.key?.type === 'Literal') return node.key.value
}

function threeImport(sourceCode, node) {
  if (node.type !== 'Identifier') return undefined
  let scope = sourceCode.getScope(node)
  while (scope) {
    const variable = scope.set.get(node.name)
    if (variable) {
      const definition = variable.defs[0]
      if (definition?.type === 'ImportBinding' && definition.parent.source.value === 'three') {
        return definition.node
      }
      return undefined
    }
    scope = scope.upper
  }
}

function threeExport(sourceCode, node) {
  if (node.type === 'MemberExpression') {
    if (threeImport(sourceCode, node.object)?.type === 'ImportNamespaceSpecifier') {
      return memberName(node)
    }
    return undefined
  }
  return threeImport(sourceCode, node)?.imported?.name
}

const threeConstructors = new Set([
  'Vector2', 'Vector3', 'Vector4', 'Quaternion', 'Matrix3', 'Matrix4', 'Euler', 'Color',
  'Box3', 'Sphere', 'Ray', 'Raycaster', 'Triangle', 'Plane', 'CatmullRomCurve3',
  'BufferGeometry', 'BufferAttribute', 'Float32BufferAttribute', 'Uint16BufferAttribute', 'Uint32BufferAttribute',
])

const nativeConstructors = new Set([
  'Array',
  'Float32Array', 'Float64Array', 'Int8Array', 'Uint8Array', 'Uint8ClampedArray',
  'Int16Array', 'Uint16Array', 'Int32Array', 'Uint32Array',
  'Map', 'Set', 'WeakMap', 'WeakSet',
])

const hotForbiddenMethods = new Set(['clone', 'computeVertexNormals', 'dispose'])
const loopTypes = new Set(['ForStatement', 'WhileStatement', 'DoWhileStatement', 'ForInStatement', 'ForOfStatement'])

function isInsideLoop(sourceCode, node) {
  return sourceCode.getAncestors(node).some(ancestor => loopTypes.has(ancestor.type))
}

function globalConstructor(sourceCode, node) {
  if (node.type !== 'Identifier' || !nativeConstructors.has(node.name)) return undefined
  let scope = sourceCode.getScope(node)
  while (scope) {
    const variable = scope.set.get(node.name)
    if (variable && variable.defs.length > 0) return undefined
    scope = scope.upper
  }
  return node.name
}

function isInsideHotFunction(sourceCode, node, functions) {
  return sourceCode.getAncestors(node).some(ancestor => {
    if (!['FunctionDeclaration', 'FunctionExpression', 'ArrowFunctionExpression'].includes(ancestor.type)) return false
    const fnName = ancestor.id?.name ?? ancestor.parent.id?.name ?? propertyKeyName(ancestor.parent)
    return !functions || functions.includes(fnName)
  })
}

const noFrameAllocations = {
  meta: {
    type: 'problem',
    schema: [{ type: 'array', items: { type: 'string' }, minItems: 1, uniqueItems: true }],
    messages: {
      reuse: '动画热路径中创建了 Three.js {{name}}。在初始化阶段分配并原地复用，参照 src/lib/shoulder-loft.js 的 fillShoulderLoft。',
      reuseNative: '动画热路径中分配了 {{name}}。请在模块级或初始化阶段预分配定长缓冲区/容器并原地复用。',
      reuseMethod: '动画热路径中调用了 .{{name}}()。请复用预分配对象或使用原地缓冲区更新（如 updateDeformedNormals）。',
      scalarLoopIo: '动画热路径循环内调用了 .{{name}}(buf, off)。高频混写类型化数组会触发 V8 多态退化，请改用标量索引直接读写数组元素。',
    },
  },
  create(context) {
    const { sourceCode } = context
    const functions = context.options[0]
    return {
      NewExpression(node) {
        const threeName = threeExport(sourceCode, node.callee)
        if (threeConstructors.has(threeName)) {
          if (isInsideHotFunction(sourceCode, node, functions)) {
            context.report({ node, messageId: 'reuse', data: { name: threeName } })
          }
          return
        }
        const nativeName = globalConstructor(sourceCode, node.callee)
        if (nativeName && isInsideHotFunction(sourceCode, node, functions)) {
          context.report({ node, messageId: 'reuseNative', data: { name: nativeName } })
        }
      },
      CallExpression(node) {
        const method = memberName(node.callee)
        if (!isInsideHotFunction(sourceCode, node, functions)) return
        if (hotForbiddenMethods.has(method)) {
          context.report({ node, messageId: 'reuseMethod', data: { name: method } })
          return
        }
        if (method === 'from' && node.callee.object?.type === 'Identifier' && node.callee.object.name === 'Array') {
          context.report({ node, messageId: 'reuseNative', data: { name: 'Array.from' } })
          return
        }
        if (method === 'toArray' && node.arguments.length === 0) {
          context.report({ node, messageId: 'reuseMethod', data: { name: 'toArray' } })
          return
        }
        if ((method === 'toArray' || method === 'fromArray') && isInsideLoop(sourceCode, node)) {
          context.report({ node, messageId: 'scalarLoopIo', data: { name: method } })
        }
      },
    }
  },
}

const axisNames = ['x', 'y', 'z']
const axisTuples = ['(q.x, 0, 0, q.w)', '(0, q.y, 0, q.w)', '(0, 0, q.z, q.w)']

function isZeroLiteral(node) {
  return node?.type === 'Literal' && node.value === 0
}

const noYAxisQuaternionProjection = {
  meta: {
    type: 'problem',
    schema: [],
    messages: {
      useSwing: '四元数的 {{tuple}} 单轴投影在 180° 处奇异且存在多轴串扰。肩关节使用 src/lib/shoulder-kinematics.js 的 armSwing(q, out)，其他关节参照其 setFromUnitVectors 与反平行兜底。',
    },
  },
  create(context) {
    const { sourceCode } = context
    function checkProjection(node) {
      if (node.arguments.length !== 4) return
      const [x, y, z, w] = node.arguments
      if (memberName(w) !== 'w') return
      const axes = [x, y, z]
      const nonZero = [0, 1, 2].filter(i => !isZeroLiteral(axes[i]))
      if (nonZero.length !== 1) return
      const index = nonZero[0]
      const component = axes[index]
      if (memberName(component) === axisNames[index]
        && sourceCode.getText(component.object) === sourceCode.getText(w.object)) {
        context.report({ node, messageId: 'useSwing', data: { tuple: axisTuples[index] } })
      }
    }
    return {
      CallExpression(node) {
        if (memberName(node.callee) === 'set') checkProjection(node)
      },
      NewExpression(node) {
        if (threeExport(sourceCode, node.callee) === 'Quaternion') checkProjection(node)
      },
    }
  },
}

const noDoubleSidedModelMaterial = {
  meta: {
    type: 'problem',
    schema: [],
    messages: {
      useFrontSide: '模型材质使用 Three.js DoubleSide。实心网格请修正朝外绕序并使用 FrontSide，参照 src/lib/shoulder-loft.js 的 sharedIndices。',
    },
  },
  create(context) {
    return {
      ImportSpecifier(node) {
        if (node.parent.source.value === 'three' && node.imported.name === 'DoubleSide') {
          context.report({ node, messageId: 'useFrontSide' })
        }
      },
      MemberExpression(node) {
        if (threeExport(context.sourceCode, node) === 'DoubleSide') {
          context.report({ node, messageId: 'useFrontSide' })
        }
      },
    }
  },
}

const noOpenMuscleShell = {
  meta: {
    type: 'problem',
    schema: [],
    messages: {
      closedSolid: '严禁新增薄壳/带状开放肌肉（t: "s" / sh / buildSheet）。所有肌束须建为水密圆润封闭实心体（如 fillShoulderLoft）。',
    },
  },
  create(context) {
    return {
      Property(node) {
        if (propertyKeyName(node) === 't' && node.value.type === 'Literal' && node.value.value === 's') {
          context.report({ node, messageId: 'closedSolid' })
        }
      },
      CallExpression(node) {
        if (node.callee.type === 'Identifier' && (node.callee.name === 'sh' || node.callee.name === 'buildSheet')) {
          context.report({ node, messageId: 'closedSolid' })
        }
      },
    }
  },
}

function isNegativeExpr(node) {
  if (!node) return false
  if (node.type === 'Literal' && typeof node.value === 'number') return node.value < 0
  return node.type === 'UnaryExpression' && node.operator === '-'
}

function blockReferencesIndex(block, visitorKeys) {
  if (!block) return false
  const stack = [block]
  while (stack.length > 0) {
    const current = stack.pop()
    if (!current || typeof current !== 'object') continue
    if (memberName(current) === 'index') return true
    for (const key of visitorKeys[current.type] || []) {
      const child = current[key]
      if (Array.isArray(child)) {
        for (const item of child) if (item) stack.push(item)
      } else if (child) {
        stack.push(child)
      }
    }
  }
  return false
}

const noMirrorNegativeScale = {
  meta: {
    type: 'problem',
    schema: [],
    messages: {
      mirrorWinding: '禁止使用未同步翻转三角面绕序的负缩放镜像（det = -1 会反置外向法线与阴影偏移）。请同时反转顶点坐标与三角形索引绕序，或使用 mirrorShape。',
    },
  },
  create(context) {
    const { sourceCode } = context
    return {
      AssignmentExpression(node) {
        if (node.left.type !== 'MemberExpression') return
        if (!axisNames.includes(memberName(node.left)) || memberName(node.left.object) !== 'scale') return
        if (node.right.type === 'Literal' && typeof node.right.value === 'number' && node.right.value > 0) return
        context.report({ node, messageId: 'mirrorWinding' })
      },
      CallExpression(node) {
        const method = memberName(node.callee)
        if (method === 'set' && memberName(node.callee.object) === 'scale' && node.arguments.some(isNegativeExpr)) {
          context.report({ node, messageId: 'mirrorWinding' })
          return
        }
        if (method === 'scale' && node.arguments.length === 3 && node.arguments.some(isNegativeExpr)) {
          const block = sourceCode.getAncestors(node).findLast(ancestor => ancestor.type === 'BlockStatement')
          if (!blockReferencesIndex(block, sourceCode.visitorKeys)) {
            context.report({ node, messageId: 'mirrorWinding' })
          }
        }
      },
    }
  },
}

export default {
  rules: {
    'no-frame-allocations': noFrameAllocations,
    'no-y-axis-quaternion-projection': noYAxisQuaternionProjection,
    'no-double-sided-model-material': noDoubleSidedModelMaterial,
    'no-open-muscle-shell': noOpenMuscleShell,
    'no-mirror-negative-scale': noMirrorNegativeScale,
  },
}
