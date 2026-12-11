const { contextBridge, ipcRenderer } = require('electron');

contextBridge.exposeInMainWorld('vigilance', Object.freeze({
  getAppVersion: () => ipcRenderer.invoke('app:get-version'),
  getBackendUrl: () => ipcRenderer.invoke('backend:get-url'),
  getBackendStatus: () => ipcRenderer.invoke('backend:get-status'),
  onBackendStatus: (callback) => {
    if (typeof callback !== 'function') throw new TypeError('A callback is required.');
    const listener = (_event, status) => callback(status);
    ipcRenderer.on('backend:status', listener);
    return () => ipcRenderer.removeListener('backend:status', listener);
  },
}));
