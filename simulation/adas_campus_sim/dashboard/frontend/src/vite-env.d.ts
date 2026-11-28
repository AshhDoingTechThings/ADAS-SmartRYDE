/// <reference types="vite/client" />

interface ImportMetaEnv {
  /** Optional absolute backend URL (default: same origin). */
  readonly VITE_API_BASE?: string;
}

interface ImportMeta {
  readonly env: ImportMetaEnv;
}
