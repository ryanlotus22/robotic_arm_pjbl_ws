// Komunikasi dengan server panel: REST JSON (fetch) dan aliran keadaan (Server-Sent Events).

export class ApiError extends Error {
  constructor(message, status) {
    super(message);
    this.status = status;
  }
}

async function request(method, path, body) {
  const options = { method, cache: 'no-store', headers: {} };
  if (method === 'POST' || method === 'PUT') {
    options.headers['Content-Type'] = 'application/json';
    options.body = JSON.stringify(body ?? {});
  }
  let res;
  try {
    res = await fetch(path, options);
  } catch {
    throw new ApiError('Server panel tidak bisa dihubungi. Pastikan panel_operator masih berjalan.', 0);
  }
  let data = null;
  try {
    data = await res.json();
  } catch {
    data = null;
  }
  if (!res.ok || !data || data.ok === false) {
    throw new ApiError((data && data.error) || `Permintaan gagal (HTTP ${res.status})`, res.status);
  }
  return data;
}

export const api = {
  get: (path) => request('GET', path),
  post: (path, body) => request('POST', path, body),
  put: (path, body) => request('PUT', path, body),
  del: (path) => request('DELETE', path),
};

// Sambungan event dari server; tersambung ulang otomatis jika server mati/restart.
// handlers: { open(), close(), hello(data), state(data), log(entry), data(info), settings(s) }
export function connectEvents(handlers) {
  let source = null;
  let connected = false;
  let lastMessage = 0;
  let retryTimer = null;

  const setConnected = (value) => {
    if (connected === value) return;
    connected = value;
    if (value) handlers.open?.();
    else handlers.close?.();
  };

  const open = () => {
    clearTimeout(retryTimer);
    if (source) source.close();
    source = new EventSource('/api/events');
    lastMessage = Date.now();
    const listen = (name, fn) => source.addEventListener(name, (event) => {
      lastMessage = Date.now();
      let data;
      try {
        data = JSON.parse(event.data);
      } catch {
        return;
      }
      fn(data);
    });
    listen('hello', (data) => {
      setConnected(true);
      handlers.hello?.(data);
    });
    for (const name of ['state', 'log', 'data', 'settings']) listen(name, (data) => handlers[name]?.(data));
    source.onerror = () => {
      setConnected(false);
      if (source.readyState === EventSource.CLOSED) retryTimer = setTimeout(open, 2000);
    };
  };

  // keadaan dikirim 25x per detik: jika lama tidak ada kabar, sambungan dianggap putus
  setInterval(() => {
    if (Date.now() - lastMessage > 6000) {
      setConnected(false);
      open();
    }
  }, 2000);

  open();
  return { isConnected: () => connected };
}
