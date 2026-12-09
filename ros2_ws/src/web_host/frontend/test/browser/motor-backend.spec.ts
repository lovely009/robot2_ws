import { expect, test } from '@playwright/test';
import { installBffRouteMock } from './helpers/bff_mock';

test('多路电机后端提交双通道配置并按通道添加节点', async ({ page }) => {
  const errors: string[] = [];
  let failedSecondChannel = false;
  page.on('pageerror', e => errors.push(e.message));
  const mock = await installBffRouteMock(page, {
    controlMode: 'bench',
    robotModel: 'full_body_robot',
    onService: (service, args) => {
      if (['/bench/options', '/bench/get_options'].includes(service)) {
        return {
          can_interfaces_json: '[]', serial_ports_json: '[]', simulation_models: ['full_body_robot'],
          mujoco_models: ['full_body_robot'], usbcanfd_devices_json: JSON.stringify([
            { index: 0, label: '创芯双通道', accessible: true }]),
        };
      }
      if (service === '/bench/start_motor_backend') {
        return {
          ok: true, error: '', text: '',
          status_json: JSON.stringify({
            motor_backend: {
              state: 'running',
              config: {
                transport: 'multi', model: 'full_body_robot',
                channels: JSON.parse(args.sim_channels_json),
              },
            },
          }),
        };
      }
      if (service === '/bench/motor_backend_command') {
        if (JSON.parse(args.request_json).cmd === 'add') failedSecondChannel = true;
        return {
          ok: true, error: '', status_json: '{}', text: '',
          response_json: JSON.stringify({
            ok: true, motors: [{ id: 1, kind: 'cerb', model: 'r48', linked: true, enabled: false, bus: 0 }],
            channels: [{ bus: 0 }, {
              bus: 1, ...(failedSecondChannel
                ? { state: 'failed', error: 'USB disconnected' } : {}),
            }],
          }),
        };
      }
      return undefined;
    },
  });
  const requests = mock.services;
  await page.goto('/workbench/#/sim');
  await expect(page.locator('#simModel')).toHaveValue('full_body_robot');
  await page.locator('#motorBackendTransport').selectOption('multi');
  await expect(page.locator('#simTransport')).toHaveValue('multi');
  const rows = page.locator('[data-sim-route]');
  await expect(rows).toHaveCount(4);
  await expect(rows.nth(3)).toHaveAccessibleName('通道 4');
  await rows.nth(1).locator('[data-route-enabled]').check();
  await page.locator('#simMultiFields').screenshot({path:test.info().outputPath('motor-routes.png')});
  await page.locator('#simBusIsolated').check();
  await page.locator('#btnMotorBackendStart').click();
  await expect.poll(() => requests.filter(r => r.service === '/bench/start_motor_backend').length).toBe(1);
  const request = requests.find(r => r.service === '/bench/start_motor_backend')!.args;
  expect(JSON.parse(request.sim_channels_json)).toEqual([
    {bus:0,transport:'usbcanfd',device:0,channel:0},
    {bus:1,transport:'usbcanfd',device:0,channel:1}]);
  await expect(page.locator('#simMotorList')).toContainText('#1 CERB R48');
  await page.locator('#simMotorAddId').fill('37');
  await page.locator('#btnSimMotorAdd').click();
  await expect.poll(() => requests.filter(r => r.service === '/bench/motor_backend_command'
    && JSON.parse(r.args.request_json).cmd === 'add').length).toBe(1);
  const add = requests.find(r => r.service === '/bench/motor_backend_command'
    && JSON.parse(r.args.request_json).cmd === 'add')!;
  expect(JSON.parse(add.args.request_json).bus).toBeUndefined();
  await expect(page.locator('#simMotorHint')).toContainText('通道 2 故障：USB disconnected');
  await page.screenshot({path:test.info().outputPath("motor-backend.png"),fullPage:true});
  expect(errors).toEqual([]);
});
