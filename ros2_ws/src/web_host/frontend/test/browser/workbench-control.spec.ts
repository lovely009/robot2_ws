import {test, expect} from '@playwright/test';
import { installBffRouteMock } from './helpers/bff_mock';

test('工作台模型可选，普通策略直接发布，无托管流程', async ({page}) => {
  await page.route(/\.stl(?:\?|$)/i, route=>route.fulfill({status:404,body:''}));
  const mock = await installBffRouteMock(page, {
    controlMode: 'bench',
    models: ['full_body_robot', 'robot_leg'],
  });
  const publishes = mock.publishes;
  await page.goto('/workbench/');
  await expect(page.getByLabel('整机托管控制')).toHaveCount(0);
  await expect(page.locator('#armModel')).toBeEnabled();
  await page.locator('#armModel').selectOption('robot_leg');
  await expect(page.locator('#armModel')).toHaveValue('robot_leg');
  await expect(page.locator('#polRows, #cmdRows, .object-heading')).toHaveCount(0);
  await expect(page.getByRole('button',{name:'检查器',exact:true})).toHaveCount(0);
  await expect(page.locator('.device-details-area')).toBeHidden();
  expect(publishes.filter(m=>m.topic==='/motor/policy_array')).toEqual([]);
  expect(publishes.every(m=>!m.topic.startsWith('/robot/'))).toBe(true);
});
