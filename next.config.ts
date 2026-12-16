import type { NextConfig } from 'next'
import { execFileSync } from 'node:child_process'

const nextConfig: NextConfig = {
  output: 'export',
  trailingSlash: true,
  images: { unoptimized: true },
  env: {
    NEXT_PUBLIC_COMMIT: execFileSync('git', ['rev-parse', 'HEAD'], { encoding: 'utf8' }).trim(),
    NEXT_PUBLIC_BUILT: new Date().toISOString().slice(0, 10),
  },
}

export default nextConfig
