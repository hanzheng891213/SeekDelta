import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'

export default defineConfig({
  plugins: [vue()],
  server: {
    host: '127.0.0.1',
    port: 5690,
    strictPort: true,
    watch: {
      // 文档、参考与测试产物不参与前端构建；同时跳过编辑器原子写入产生的瞬态目录。
      ignored: ['**/*.tmpdir', '**/*.tmpdir/**', '**/docs/**', '**/references/**', '**/test-results/**'],
    },
  },
  preview: {
    host: '127.0.0.1',
    port: 5691,
    strictPort: true,
  },
  build: {
    target: 'es2022',
    sourcemap: false,
  },
})
