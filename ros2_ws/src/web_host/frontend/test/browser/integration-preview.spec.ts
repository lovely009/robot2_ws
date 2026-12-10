import { test, expect } from '@playwright/test';
import { mkdirSync } from 'node:fs';
import { join } from 'node:path';
import { installBffRouteMock } from './helpers/bff_mock';

// Offline review only. IDs and bus assignments are deliberately fictional.
const capturePrefix = process.env.UI_EVIDENCE_PHASE || 'integration-after';
const captureDirectory = process.env.UI_EVIDENCE_DIR || 'test-results/ui-evidence';

test('整合预览仅消费模拟状态，导航与重连不产生运动授权', async ({page}) => {
  mkdirSync(captureDirectory, {recursive:true});
  test.setTimeout(90000);
  const errors: string[] = [];
  page.on('pageerror', error => errors.push(error.message));
  const mock = await installBffRouteMock(page, {
    controlMode: 'bench',
    robotModel: 'full_body_robot',
    models: ['full_body_robot'],
    transmissions: { model: 'full_body_robot', groups: [], direct_joints: {} },
    fixtures: {
      '/motor/state': {
        schema_version: 8, session_id: 1, sequence: 1,
        motors: Array.from({ length: 37 }, (_, i) => ({
          motor_id: i + 1, online: true, lifecycle: 3, temperature: 25, unified_fault_code: 0,
        })),
      },
      '/motor/motion': {
        states: Array.from({ length: 37 }, (_, i) => ({
          motor_id: i + 1, position: i * .01, velocity: 0, effort: 0, state_age_ms: 5,
        })),
      },
    },
    onService: (service) => {
      if (service === '/motor/get_device_info') {
        return {
          info: {
            topology: Array.from({ length: 37 }, (_, i) => ({
              motor_id: i + 1, online: true, model_name: '模拟 CERB · 非实测', bus_index: i % 3, lifecycle: 3,
            })),
            params: [],
          },
        };
      }
      return undefined;
    },
  });
  const publishes = mock.publishes;
  const services = mock.services;
  await page.goto('/workbench/#/run');
  await expect(page.locator('.startup-status')).toHaveCount(0);
  await expect(page.locator('.motor-card')).toHaveCount(37);
  await expect(page.locator('.app-footer, .heading-description, .host-limits')).toHaveCount(0);
  await expect(page.getByLabel('整机托管控制')).toHaveCount(0);
  await expect(page.getByRole('button', {name:'武装', exact:true})).toHaveCount(0);
  await expect(page.locator('canvas[data-model-rendered="true"]')).toHaveCount(1, {timeout:20000});
  await page.evaluate(() => {
    const badge = document.createElement('div');
    badge.textContent = '模拟数据 · 37轴/总线分配为虚构 · 非实测 · 整合未验收';
    badge.dataset.evidenceBanner = 'true';
    badge.style.cssText = 'position:fixed;top:10px;right:12px;z-index:999;pointer-events:none;background:#443417;color:#ffe1a2;border:1px solid #b8954d;padding:6px 12px;font:12px sans-serif;max-width:75vw;border-radius:5px';
    document.body.append(badge);
  });
  await page.screenshot({path:join(captureDirectory, `${capturePrefix}-desktop.png`)});
  for (const scene of ['设备工作台','仿真工作台','动作工作台','调试工作台']) {
    await page.getByRole('button', {name:scene, exact:true}).click();
    if (scene === '调试工作台') {
      await expect(page.locator('.inspector-dock')).toBeVisible();
    } else {
      await expect(page.getByRole('heading', {name:scene, exact:true})).toBeVisible();
    }
    if (scene === '设备工作台') {
      await expect(page.getByRole('navigation', {name:'设备参数查询'})).toBeVisible();
      await expect(page.locator('.device-connection')).toHaveCount(0);
      await expect(page.locator('#paramSummary')).toHaveCount(0);
      await expect(page.locator('#paramSelectionHint')).toBeVisible();
      await page.screenshot({path:join(captureDirectory, `${capturePrefix}-device.png`)});
    }
  }
  await expect(page.getByRole('region', {name:'控制权租约'})).toBeVisible();
  await expect(page.locator('#rosUrl')).toHaveCount(0);
  await page.setViewportSize({width:390,height:844});
  await page.evaluate(() => {
    const badge=document.querySelector<HTMLElement>('[data-evidence-banner]')!;
    badge.textContent='模拟 · 37轴/总线为虚构 · 非实测 · 未验收';
    badge.style.fontSize='10px';badge.style.maxWidth='220px';badge.style.padding='5px 7px';
  });
  await expect(page.getByRole('navigation', {name:'工作区面板'})).toBeVisible();
  expect((await page.locator('.main-nav').boundingBox())!.width).toBe(52);
  await page.getByRole('button', {name:/^电机\s*37$/}).click();
  await page.locator('.motor-card[data-id="37"]').click();
  await expect(page.getByRole('button', {name:'检查器', exact:true})).toHaveCount(0);
  await expect(page.locator('.object-heading')).toHaveCount(0);
  await page.getByRole('button', {name:'观察', exact:true}).click();
  await expect(page.locator('.observer-head')).toBeInViewport();
  await page.getByRole('button', {name:'收起观察区', exact:true}).click();
  await page.getByRole('button', {name:'展开观察区', exact:true}).click();
  await page.getByRole('button', {name:'工作区', exact:true}).click();
  await expect(page.locator('#rosUrl')).toHaveCount(0);
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
  await page.screenshot({path:join(captureDirectory, `${capturePrefix}-mobile.png`)});
  expect(publishes).toEqual([]);
  expect(services.every(s => s.service.startsWith('/bench/') || s.service === '/bench_manager/set_parameters_atomically' || s.service === '/motor/get_device_info')).toBe(true);
  expect(errors).toEqual([]);
});

test('运行配置加载失败时展示恢复入口且不建立控制连接', async ({page}) => {
  let websocketCount = 0;
  await page.route('**/api/**', route => route.fulfill({json:{models:[], motor_types:{}}}));
  await page.route('**/api/runtime', route => route.fulfill({status:503, json:{error:'fixture unavailable'}}));
  await page.routeWebSocket('**', socket => {websocketCount++; socket.close();});
  await page.goto('/workbench/');
  await expect(page.getByRole('alert').filter({hasText:'工作区加载失败'})).toBeVisible();
  await expect(page.getByRole('button', {name:'重新加载页面'})).toBeVisible();
  await expect(page.getByLabel('整机托管控制')).toHaveCount(0);
  expect(websocketCount).toBe(0);
});
