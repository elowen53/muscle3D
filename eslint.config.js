import js from '@eslint/js'
import { defineConfig, globalIgnores } from 'eslint/config'
import reactHooks from 'eslint-plugin-react-hooks'
import globals from 'globals'
import anatomy from './scripts/eslint/anatomy-rules.js'

const hotFunctions = {
  'src/lib/anatomy-model.js': ['applyPose'],
  'src/lib/anatomy-skinning.js': ['skinAll', 'skinRigid', 'mirrorShape', 'rebuild'],
  'src/lib/anatomy-surfaces.js': ['buildTube'],
  'src/lib/atlas-scene.js': ['frame', 'updCam'],
  'src/lib/knee.js': ['tibialGlide', 'positionPatella'],
  'src/lib/muscle-surface.js': ['updateDeformedNormals', 'smoothMuscleSeam'],
  'src/lib/pelvis.js': ['hipRotation'],
  'src/lib/rotator-cuff.js': ['guideSupraspinatus'],
  'src/lib/scapular-muscles.js': ['preparePose', 'computeBundle', 'ensureSoftBed', 'updateInto'],
  'src/lib/scapulothoracic.js': ['ribEnvelopeOffset', 'scapulothoracicGaps'],
  'src/lib/shoulder-kinematics.js': ['armSwing'],
  'src/lib/shoulder-loft.js': [
    'createWrapFrame', 'makeObstacle', 'clearanceLiftFast', 'torsoClearanceLift', 'routeStrandFast',
    'sampleStrandAt', 'prepareCentripetalKnots', 'evalCentripetal', 'rejectInPlace', 'fillShoulderLoft',
  ],
}

export default defineConfig(
  globalIgnores(['dist/', 'coverage/', 'test-results/', 'playwright-report/', '.vite/']),
  {
    files: ['**/*.{js,mjs,cjs,jsx}'],
    extends: [js.configs.recommended],
    linterOptions: { noInlineConfig: true },
    rules: {
      eqeqeq: 'error',
      'max-lines': ['error', 800],
      'no-unused-vars': ['error', {
        args: 'all', argsIgnorePattern: '^_', caughtErrors: 'all', reportUsedIgnorePattern: true,
      }],
    },
  },
  {
    files: ['*.config.js', '{scripts,tests}/**/*.{js,mjs}'],
    languageOptions: { globals: globals.nodeBuiltin },
  },
  {
    files: ['src/**/*.{js,jsx}'],
    languageOptions: { globals: { console: 'readonly' } },
    extends: [reactHooks.configs.flat.recommended],
    rules: { 'react-hooks/exhaustive-deps': 'error' },
  },
  {
    files: ['src/**/*.jsx', 'src/lib/atlas-scene.js'],
    languageOptions: { globals: globals.browser, parserOptions: { ecmaFeatures: { jsx: true } } },
  },
  {
    files: ['src/lib/**/*.js'],
    plugins: { anatomy },
    rules: {
      'anatomy/no-y-axis-quaternion-projection': 'error',
      'anatomy/no-double-sided-model-material': 'error',
      'anatomy/no-open-muscle-shell': 'error',
      'anatomy/no-mirror-negative-scale': 'error',
    },
  },
  {
    files: ['src/lib/**/*.hot.js'],
    rules: { 'anatomy/no-frame-allocations': 'error' },
  },
  ...Object.entries(hotFunctions).map(([file, functions]) => ({
    files: [file],
    rules: { 'anatomy/no-frame-allocations': ['error', functions] },
  })),
)
