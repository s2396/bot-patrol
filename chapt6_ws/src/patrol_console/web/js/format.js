/* 页面共用的格式化小工具 */
export function fmt(value, digits = 2) {
  if (value === null || value === undefined || value === '') return '—';
  const number = Number(value);
  if (Number.isNaN(number)) return '—';
  return number.toFixed(digits);
}

export function clock(seconds) {
  const total = Math.max(0, Math.round(Number(seconds) || 0));
  const h = Math.floor(total / 3600);
  const m = Math.floor((total % 3600) / 60);
  const s = total % 60;
  const pad = (n) => String(n).padStart(2, '0');
  return h > 0 ? `${h}:${pad(m)}:${pad(s)}` : `${pad(m)}:${pad(s)}`;
}

export function bytes(size) {
  const value = Number(size) || 0;
  if (value > 1024 * 1024) return `${(value / 1024 / 1024).toFixed(1)} MB`;
  if (value > 1024) return `${(value / 1024).toFixed(0)} KB`;
  return `${value} B`;
}

export function stamp(ts) {
  if (!ts) return '—';
  const date = new Date(Number(ts) * 1000);
  return date.toLocaleString('zh-CN', { hour12: false });
}

export function modeText(mode) {
  return { idle: '空闲', mapping: '建图中', navigation: '导航中' }[mode] || (mode || '空闲');
}
