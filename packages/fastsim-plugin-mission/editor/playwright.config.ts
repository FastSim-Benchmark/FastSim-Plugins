import { defineConfig } from '@playwright/test';

export default defineConfig({
  testDir: './tests/e2e',
  fullyParallel: false,
  workers: 1,
  timeout: 30_000,
  expect: { timeout: 5_000 },
  // Traces capture bootstrap tokens and Authorization headers; keep them off.
  use: { channel: process.env.PLAYWRIGHT_CHANNEL, headless: true, viewport: { width: 1536, height: 960 }, trace: 'off' },
});
