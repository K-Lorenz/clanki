import { cp, mkdir, copyFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
const directory = name => fileURLToPath(new URL(name, import.meta.url));
await mkdir(directory('./dist/lab'), { recursive: true });
await cp(directory('./public/lab'), directory('./dist/lab'), { recursive: true });
await copyFile(directory('./public/lab/index.html'), directory('./dist/index.html'));
