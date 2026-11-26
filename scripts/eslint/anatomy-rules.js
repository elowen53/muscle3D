function memberName(node) {
  if (node?.type !== 'MemberExpression') return undefined
  if (!node.computed) return node.property.name
  if (node.property.type === 'Literal') return node.property.value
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

const frameConstructors = new Set(['Vector3', 'CatmullRomCurve3', 'BufferGeometry'])

const noFrameAllocations = {
  meta: {
    type: 'problem',
    schema: [{ type: 'array', items: { type: 'string' }, minItems: 1, uniqueItems: true }],
    messages: {
      reuse: '动画热路径中创建了 Three.js {{name}}。在初始化阶段分配并原地复用，参照 src/lib/shoulder-loft.js 的 fillShoulderLoft。',
    },
  },
  create(context) {
    const { sourceCode } = context
    const functions = context.options[0]
    return {
      NewExpression(node) {
        const name = threeExport(sourceCode, node.callee)
        if (!frameConstructors.has(name)) return
        const inHotFunction = sourceCode.getAncestors(node).some(ancestor => {
          if (!['FunctionDeclaration', 'FunctionExpression', 'ArrowFunctionExpression'].includes(ancestor.type)) return false
          const name = ancestor.id?.name ?? ancestor.parent.id?.name
          return !functions || functions.includes(name)
        })
        if (inHotFunction) context.report({ node, messageId: 'reuse', data: { name } })
      },
    }
  },
}

const noYAxisQuaternionProjection = {
  meta: {
    type: 'problem',
    schema: [],
    messages: {
      useSwing: '四元数的 (0, q.y, 0, q.w) 投影在 180° 处奇异。肩关节使用 src/lib/shoulder-kinematics.js 的 armSwing(q, out)，其他关节参照其 setFromUnitVectors 与反平行兜底。',
    },
  },
  create(context) {
    const { sourceCode } = context
    function checkProjection(node) {
      if (node.arguments.length !== 4) return
      const [x, y, z, w] = node.arguments
      if (x.type === 'Literal' && x.value === 0 && z.type === 'Literal' && z.value === 0
        && memberName(y) === 'y' && memberName(w) === 'w'
        && sourceCode.getText(y.object) === sourceCode.getText(w.object)) {
        context.report({ node, messageId: 'useSwing' })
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

export default {
  rules: {
    'no-frame-allocations': noFrameAllocations,
    'no-y-axis-quaternion-projection': noYAxisQuaternionProjection,
    'no-double-sided-model-material': noDoubleSidedModelMaterial,
  },
}
