import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it } from 'vitest';
import { Diagnostics } from './Panels';
import type { Device } from './types';

it('shows a paused SDK channel and leaves an unknown bus counter unavailable', () => {
  const device = { diagnostics: { values: { transport: { bus_errors: null }, channels: [{ channel: 'angles', requested_hz: 100, achieved_hz: 0, timeouts: 3, missed_deadlines: 0, paused: true }] } } } as unknown as Device;
  const html = renderToStaticMarkup(<Diagnostics device={device}/>);
  expect(html).toContain('已暂停');
  expect(html).toContain('未提供');
});

it('parses the ROS paused flag without treating the string False as true', () => {
  const values = { channel_angles_requested_hz: '100', channel_angles_achieved_hz: '99', channel_angles_timeouts: '0', channel_angles_missed_deadlines: '0', channel_angles_paused: 'False' };
  const device = { diagnostics: { values } } as unknown as Device;
  expect(renderToStaticMarkup(<Diagnostics device={device}/>)).not.toContain('已暂停');
  values.channel_angles_paused = 'True';
  expect(renderToStaticMarkup(<Diagnostics device={device}/>)).toContain('已暂停');
});

it('shows decoded device faults alongside transport counters', () => {
  const device = { diagnostics: { values: { transport_bus_errors: '0' } }, faults: { message: '设备报告故障', values: { thumb: 'over_current: 过流' }, age_s: .2 } } as unknown as Device;
  const html = renderToStaticMarkup(<Diagnostics device={device}/>);
  expect(html).toContain('over_current: 过流');
  expect(html).toContain('总线错误');
});
