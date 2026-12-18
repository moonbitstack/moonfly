/* moonfly site runtime: theme (system / light / dark / scheduled with IANA timezone),
   language (en / zh, first visit follows the browser), logo easter egg, scroll state,
   reveal animations and the selection guards. */
(function () {
  "use strict";
  var root = document.documentElement;
  var STORE = { theme: "moonfly.theme", tz: "moonfly.tz", lang: "moonfly.lang" };
  var MARKS = {"loop":{"paths":["M89.12 50.60C89.20 51.37 89.86 53.57 90.12 55.05C90.38 56.53 90.56 58.02 90.65 59.50C90.74 60.98 90.74 62.47 90.65 63.94C90.55 65.41 90.37 66.87 90.10 68.31C89.83 69.74 89.47 71.16 89.03 72.54C88.59 73.92 88.06 75.28 87.45 76.58C86.85 77.88 86.16 79.15 85.40 80.37C84.65 81.58 83.81 82.74 82.91 83.84C82.02 84.94 81.05 85.99 80.03 86.96C79.01 87.94 77.92 88.85 76.80 89.68C75.67 90.52 74.49 91.29 73.27 91.97C72.06 92.65 70.80 93.26 69.51 93.79C68.23 94.32 66.91 94.76 65.57 95.12C64.24 95.48 62.88 95.76 61.52 95.95C60.16 96.14 58.78 96.25 57.41 96.27C56.04 96.29 54.66 96.23 53.31 96.08C51.95 95.93 50.60 95.70 49.27 95.38C47.95 95.07 46.64 94.67 45.37 94.19C44.10 93.72 42.85 93.16 41.65 92.54C40.45 91.91 39.28 91.20 38.17 90.43C37.06 89.67 35.99 88.82 34.98 87.92C33.98 87.02 33.02 86.06 32.13 85.04C31.25 84.02 30.42 82.95 29.67 81.83C28.91 80.71 28.22 79.54 27.61 78.34C27.01 77.14 26.47 75.89 26.02 74.62C25.56 73.35 25.18 72.04 24.89 70.73C24.60 69.41 24.39 68.06 24.26 66.72C24.14 65.38 24.10 64.01 24.14 62.66C24.18 61.31 24.31 59.96 24.53 58.62C24.74 57.28 25.04 55.95 25.42 54.65C25.79 53.35 26.26 52.06 26.80 50.81C27.34 49.57 27.96 48.35 28.65 47.18C29.34 46.00 30.12 44.87 30.95 43.79C31.79 42.71 32.70 41.68 33.66 40.71C34.63 39.74 35.67 38.83 36.75 37.98C37.83 37.14 38.98 36.36 40.16 35.66C41.35 34.96 42.58 34.33 43.85 33.78C45.12 33.23 46.43 32.75 47.76 32.36C49.09 31.98 50.40 31.67 51.83 31.45C53.26 31.23 54.78 31.26 56.35 31.03C57.93 30.80 59.69 30.40 61.26 30.06C62.83 29.72 64.32 29.38 65.79 29.01C67.26 28.65 68.69 28.28 70.08 27.89C71.47 27.50 72.82 27.10 74.15 26.68C75.47 26.27 76.76 25.84 78.02 25.41C79.28 24.97 80.51 24.53 81.71 24.07C82.92 23.61 84.10 23.15 85.26 22.67C86.42 22.20 87.55 21.72 88.67 21.23C89.79 20.74 90.89 20.24 91.98 19.73C93.07 19.23 94.14 18.72 95.20 18.20C96.27 17.68 97.32 17.16 98.36 16.63C99.41 16.10 100.45 15.56 101.49 15.02C102.54 14.49 103.57 13.94 104.61 13.39C105.65 12.84 106.69 12.29 107.74 11.73C108.79 11.17 109.85 10.61 110.91 10.03C111.97 9.45 113.60 8.59 114.11 8.25C114.63 7.91 114.02 8.04 114.00 8.00C113.98 7.96 114.02 8.04 114.00 8.00C113.98 7.96 114.48 7.59 113.89 7.75C113.29 7.91 111.56 8.55 110.43 8.97C109.29 9.38 108.18 9.82 107.07 10.26C105.96 10.69 104.86 11.12 103.77 11.56C102.68 11.99 101.59 12.42 100.51 12.85C99.42 13.28 98.34 13.71 97.25 14.13C96.17 14.55 95.08 14.97 93.99 15.38C92.89 15.79 91.80 16.20 90.69 16.60C89.58 17.00 88.46 17.39 87.33 17.77C86.20 18.16 85.05 18.54 83.89 18.90C82.73 19.27 81.55 19.63 80.35 19.98C79.15 20.33 77.93 20.66 76.68 20.99C75.43 21.32 74.16 21.64 72.85 21.94C71.55 22.25 70.22 22.54 68.85 22.82C67.48 23.10 66.09 23.37 64.65 23.63C63.21 23.88 61.72 24.12 60.22 24.35C58.72 24.57 57.18 24.84 55.65 24.97C54.11 25.10 52.61 24.97 51.02 25.13C49.43 25.30 47.71 25.58 46.09 25.96C44.47 26.34 42.86 26.83 41.29 27.42C39.73 28.01 38.19 28.70 36.71 29.49C35.23 30.28 33.79 31.17 32.42 32.14C31.06 33.11 29.74 34.18 28.50 35.33C27.27 36.47 26.09 37.70 25.02 39.00C23.94 40.29 22.93 41.67 22.02 43.10C21.12 44.52 20.30 46.02 19.58 47.56C18.87 49.09 18.24 50.68 17.73 52.30C17.22 53.92 16.80 55.58 16.50 57.25C16.20 58.92 16.01 60.62 15.92 62.32C15.84 64.02 15.86 65.73 16.00 67.43C16.13 69.12 16.38 70.83 16.73 72.49C17.09 74.15 17.55 75.81 18.11 77.42C18.68 79.02 19.35 80.60 20.12 82.12C20.89 83.64 21.76 85.13 22.71 86.54C23.67 87.94 24.73 89.30 25.86 90.57C26.99 91.85 28.21 93.05 29.50 94.17C30.78 95.28 32.15 96.32 33.57 97.26C34.99 98.19 36.48 99.04 38.00 99.79C39.53 100.53 41.11 101.18 42.72 101.72C44.32 102.26 45.98 102.69 47.64 103.02C49.29 103.34 50.99 103.56 52.67 103.67C54.35 103.77 56.05 103.77 57.73 103.66C59.41 103.55 61.09 103.32 62.74 103.00C64.38 102.67 66.01 102.23 67.60 101.69C69.18 101.16 70.74 100.51 72.23 99.78C73.72 99.04 75.18 98.21 76.56 97.29C77.94 96.37 79.27 95.35 80.51 94.27C81.76 93.19 82.94 92.01 84.02 90.78C85.11 89.55 86.12 88.24 87.04 86.88C87.95 85.53 88.78 84.11 89.51 82.65C90.24 81.20 90.87 79.69 91.40 78.16C91.93 76.63 92.35 75.06 92.68 73.49C93.00 71.91 93.22 70.31 93.33 68.72C93.44 67.12 93.45 65.52 93.35 63.93C93.26 62.35 93.05 60.77 92.75 59.23C92.44 57.68 92.04 56.15 91.52 54.68C91.00 53.21 90.04 51.11 89.64 50.43C89.24 49.75 89.04 49.83 89.12 50.60Z"],"dot":["108","30","4.6"]},"swift":{"paths":["M8.19 62.17C8.78 61.87 10.34 60.75 11.36 60.02C12.38 59.29 13.34 58.52 14.32 57.80C15.30 57.08 16.27 56.37 17.24 55.69C18.21 55.02 19.17 54.36 20.13 53.75C21.08 53.13 22.04 52.55 22.98 52.00C23.92 51.46 24.85 50.95 25.78 50.49C26.70 50.03 27.61 49.60 28.51 49.23C29.41 48.86 30.29 48.54 31.16 48.26C32.03 47.99 32.89 47.76 33.72 47.59C34.56 47.41 35.38 47.29 36.18 47.22C36.99 47.15 37.77 47.13 38.55 47.16C39.33 47.20 40.09 47.28 40.86 47.42C41.62 47.56 42.37 47.75 43.14 48.01C43.90 48.27 44.67 48.59 45.45 48.98C46.24 49.37 47.03 49.82 47.86 50.35C48.69 50.88 49.54 51.48 50.42 52.17C51.30 52.85 52.67 54.03 53.14 54.46C53.62 54.88 53.14 54.49 53.27 54.70C53.40 54.90 53.70 55.37 53.93 55.70C54.15 56.04 54.37 56.37 54.60 56.70C54.83 57.03 55.05 57.36 55.29 57.69C55.52 58.01 55.76 58.34 55.99 58.66C56.23 58.97 56.47 59.29 56.72 59.60C56.96 59.91 57.21 60.21 57.46 60.51C57.71 60.81 57.96 61.11 58.22 61.39C58.48 61.68 58.74 61.96 59.00 62.23C59.26 62.50 59.53 62.76 59.79 63.01C60.06 63.26 60.33 63.51 60.61 63.74C60.88 63.97 61.16 64.19 61.44 64.40C61.72 64.61 62.01 64.81 62.29 64.99C62.58 65.18 62.87 65.35 63.16 65.50C63.45 65.65 63.75 65.79 64.04 65.90C64.34 66.01 64.64 66.13 64.94 66.18C65.25 66.23 65.70 66.25 65.88 66.22C66.05 66.19 65.98 66.04 66.00 66.00C66.02 65.96 65.98 66.04 66.00 66.00C66.02 65.96 66.18 65.94 66.12 65.78C66.07 65.62 65.82 65.27 65.67 65.03C65.51 64.80 65.36 64.59 65.21 64.37C65.06 64.14 64.92 63.92 64.78 63.68C64.64 63.45 64.50 63.21 64.37 62.96C64.23 62.71 64.10 62.46 63.97 62.19C63.84 61.93 63.71 61.66 63.58 61.39C63.45 61.11 63.33 60.83 63.20 60.54C63.08 60.25 62.95 59.95 62.83 59.65C62.70 59.34 62.58 59.03 62.46 58.72C62.34 58.40 62.21 58.08 62.09 57.75C61.97 57.42 61.85 57.09 61.72 56.75C61.60 56.42 61.48 56.07 61.35 55.73C61.23 55.38 61.10 55.03 60.97 54.68C60.85 54.32 60.72 53.97 60.59 53.61C60.46 53.25 60.33 52.88 60.20 52.52C60.06 52.16 60.01 51.92 59.79 51.42C59.57 50.92 59.51 50.43 58.86 49.54C58.21 48.66 56.92 47.12 55.89 46.09C54.87 45.06 53.80 44.15 52.70 43.35C51.60 42.55 50.45 41.87 49.30 41.28C48.14 40.70 46.95 40.23 45.77 39.86C44.58 39.49 43.37 39.23 42.18 39.06C40.98 38.89 39.78 38.83 38.60 38.85C37.42 38.88 36.24 39.00 35.09 39.20C33.94 39.39 32.80 39.68 31.69 40.03C30.58 40.38 29.49 40.81 28.43 41.30C27.37 41.78 26.33 42.33 25.31 42.94C24.29 43.54 23.30 44.20 22.33 44.90C21.36 45.61 20.42 46.37 19.50 47.16C18.58 47.95 17.68 48.80 16.81 49.67C15.94 50.54 15.09 51.46 14.26 52.40C13.44 53.34 12.64 54.32 11.87 55.32C11.11 56.33 10.34 57.34 9.66 58.43C8.98 59.51 8.06 61.21 7.81 61.83C7.57 62.46 7.59 62.47 8.19 62.17Z","M66.23 66.09C66.79 65.57 68.21 63.91 69.08 62.82C69.96 61.72 70.70 60.60 71.48 59.52C72.27 58.44 73.03 57.38 73.79 56.33C74.54 55.29 75.29 54.27 76.04 53.27C76.78 52.27 77.52 51.29 78.25 50.34C78.99 49.38 79.72 48.45 80.45 47.54C81.19 46.62 81.91 45.73 82.66 44.87C83.41 44.01 84.17 43.17 84.95 42.37C85.73 41.57 86.52 40.80 87.34 40.06C88.16 39.32 88.99 38.61 89.86 37.94C90.73 37.26 91.62 36.61 92.54 36.00C93.47 35.39 94.42 34.81 95.41 34.26C96.41 33.71 97.43 33.19 98.51 32.71C99.58 32.23 100.70 31.78 101.87 31.36C103.04 30.95 104.26 30.57 105.54 30.23C106.82 29.88 108.14 29.61 109.55 29.28C110.96 28.95 113.25 28.46 113.99 28.25C114.73 28.04 114.00 28.04 114.00 28.00C114.00 27.96 114.00 28.04 114.00 28.00C114.00 27.96 114.76 28.01 114.01 27.75C113.26 27.49 111.01 26.72 109.52 26.42C108.03 26.12 106.54 26.03 105.09 25.97C103.63 25.91 102.19 25.96 100.78 26.08C99.37 26.20 97.97 26.41 96.62 26.69C95.26 26.98 93.93 27.34 92.63 27.78C91.33 28.22 90.07 28.73 88.84 29.31C87.61 29.88 86.42 30.53 85.27 31.23C84.12 31.94 83.01 32.71 81.94 33.53C80.87 34.35 79.85 35.24 78.86 36.16C77.88 37.08 76.94 38.06 76.04 39.08C75.15 40.10 74.29 41.16 73.50 42.27C72.71 43.38 71.97 44.54 71.28 45.73C70.60 46.92 69.98 48.16 69.41 49.42C68.84 50.68 68.33 51.98 67.87 53.30C67.42 54.61 67.02 55.96 66.68 57.33C66.35 58.70 66.02 60.08 65.87 61.51C65.71 62.94 65.71 65.15 65.77 65.91C65.83 66.67 65.68 66.61 66.23 66.09Z"],"dot":["98","74","4.8"]},"wind":{"paths":["M8.18 52.18C8.83 51.81 10.51 50.47 11.74 49.63C12.96 48.80 14.21 47.96 15.52 47.15C16.84 46.34 18.21 45.55 19.63 44.79C21.05 44.02 22.53 43.28 24.05 42.56C25.57 41.83 27.14 41.13 28.75 40.45C30.35 39.76 32.00 39.10 33.69 38.46C35.37 37.81 37.09 37.19 38.83 36.58C40.58 35.98 42.36 35.39 44.15 34.82C45.95 34.25 47.77 33.70 49.61 33.16C51.44 32.63 53.29 32.11 55.15 31.61C57.01 31.11 58.89 30.63 60.76 30.16C62.63 29.70 64.51 29.25 66.38 28.82C68.26 28.39 70.13 27.97 71.99 27.58C73.85 27.18 75.71 26.80 77.54 26.45C79.38 26.09 81.21 25.75 83.01 25.43C84.81 25.12 86.59 24.82 88.34 24.55C90.09 24.28 91.83 24.03 93.52 23.81C95.21 23.59 96.88 23.39 98.50 23.22C100.12 23.05 101.71 22.91 103.25 22.79C104.79 22.67 106.28 22.60 107.74 22.51C109.19 22.42 111.26 22.33 111.97 22.25C112.68 22.16 112.00 22.04 112.00 22.00C112.00 21.96 112.00 22.04 112.00 22.00C112.00 21.96 112.71 21.99 112.03 21.75C111.34 21.51 109.34 20.89 107.90 20.56C106.45 20.23 104.91 20.00 103.34 19.78C101.76 19.57 100.13 19.40 98.45 19.27C96.77 19.15 95.04 19.06 93.27 19.02C91.51 18.98 89.70 18.97 87.86 19.01C86.03 19.06 84.15 19.14 82.27 19.27C80.38 19.39 78.46 19.56 76.53 19.78C74.60 19.99 72.65 20.25 70.70 20.55C68.76 20.85 66.79 21.19 64.83 21.58C62.88 21.97 60.91 22.41 58.97 22.88C57.02 23.36 55.07 23.88 53.15 24.44C51.22 24.99 49.31 25.59 47.42 26.23C45.53 26.87 43.66 27.55 41.83 28.27C40.00 28.98 38.19 29.74 36.42 30.53C34.66 31.32 32.93 32.15 31.25 33.01C29.57 33.87 27.92 34.76 26.34 35.69C24.76 36.61 23.23 37.57 21.76 38.56C20.29 39.55 18.88 40.57 17.55 41.61C16.21 42.66 14.94 43.74 13.76 44.84C12.57 45.94 11.44 47.05 10.45 48.22C9.46 49.38 8.20 51.16 7.82 51.82C7.44 52.48 7.52 52.54 8.18 52.18Z","M16.17 72.18C16.85 71.81 18.63 70.43 19.90 69.58C21.16 68.73 22.45 67.89 23.79 67.08C25.12 66.27 26.49 65.49 27.90 64.73C29.30 63.97 30.75 63.23 32.21 62.52C33.68 61.81 35.19 61.12 36.71 60.45C38.23 59.78 39.78 59.13 41.35 58.51C42.92 57.88 44.51 57.27 46.12 56.68C47.72 56.10 49.34 55.53 50.97 54.98C52.60 54.43 54.24 53.89 55.88 53.38C57.53 52.87 59.18 52.37 60.83 51.89C62.48 51.42 64.13 50.96 65.78 50.52C67.42 50.08 69.07 49.66 70.70 49.26C72.33 48.87 73.96 48.49 75.57 48.13C77.17 47.77 78.77 47.44 80.35 47.12C81.92 46.81 83.48 46.52 85.02 46.26C86.55 46.00 88.06 45.76 89.54 45.55C91.02 45.33 92.47 45.15 93.89 44.99C95.31 44.83 96.69 44.70 98.04 44.58C99.39 44.46 101.33 44.35 101.99 44.25C102.65 44.15 102.00 44.04 102.00 44.00C102.00 43.96 102.00 44.04 102.00 44.00C102.00 43.96 102.67 43.92 102.01 43.75C101.36 43.58 99.45 43.19 98.09 42.99C96.73 42.78 95.30 42.65 93.85 42.54C92.39 42.44 90.88 42.37 89.35 42.34C87.81 42.31 86.23 42.32 84.63 42.37C83.03 42.42 81.39 42.50 79.74 42.63C78.08 42.76 76.40 42.93 74.71 43.14C73.02 43.35 71.30 43.60 69.59 43.89C67.87 44.18 66.14 44.51 64.42 44.89C62.69 45.27 60.95 45.69 59.23 46.15C57.51 46.61 55.78 47.12 54.07 47.67C52.37 48.21 50.66 48.80 48.99 49.43C47.31 50.06 45.64 50.74 44.01 51.45C42.38 52.16 40.76 52.92 39.19 53.71C37.61 54.50 36.06 55.33 34.55 56.20C33.05 57.07 31.57 57.97 30.15 58.91C28.73 59.85 27.35 60.83 26.03 61.84C24.70 62.84 23.42 63.89 22.22 64.96C21.01 66.03 19.84 67.13 18.77 68.27C17.71 69.41 16.26 71.16 15.83 71.82C15.40 72.47 15.49 72.56 16.17 72.18Z","M30.17 92.18C30.77 91.85 32.33 90.60 33.42 89.84C34.50 89.07 35.59 88.32 36.69 87.60C37.79 86.88 38.90 86.18 40.02 85.51C41.13 84.83 42.26 84.18 43.39 83.55C44.53 82.91 45.67 82.30 46.81 81.71C47.95 81.11 49.10 80.54 50.25 79.98C51.39 79.42 52.54 78.88 53.69 78.36C54.84 77.84 55.99 77.33 57.13 76.84C58.28 76.36 59.42 75.88 60.56 75.43C61.70 74.98 62.84 74.54 63.96 74.12C65.09 73.70 66.21 73.30 67.33 72.92C68.44 72.53 69.55 72.17 70.64 71.83C71.73 71.48 72.82 71.16 73.89 70.86C74.96 70.55 76.02 70.27 77.07 70.01C78.11 69.76 79.14 69.52 80.15 69.31C81.16 69.09 82.16 68.91 83.13 68.73C84.11 68.56 85.53 68.37 86.01 68.25C86.49 68.13 86.00 68.04 86.00 68.00C86.00 67.96 86.00 68.04 86.00 68.00C86.00 67.96 86.48 67.84 85.99 67.75C85.50 67.66 84.07 67.50 83.06 67.43C82.05 67.37 81.01 67.35 79.94 67.36C78.88 67.37 77.78 67.41 76.67 67.48C75.56 67.55 74.43 67.66 73.28 67.80C72.13 67.94 70.96 68.12 69.79 68.33C68.61 68.54 67.42 68.78 66.22 69.06C65.02 69.35 63.81 69.66 62.60 70.02C61.39 70.38 60.18 70.77 58.97 71.20C57.76 71.63 56.54 72.10 55.34 72.61C54.13 73.12 52.93 73.66 51.74 74.25C50.55 74.83 49.37 75.46 48.21 76.12C47.05 76.78 45.89 77.48 44.76 78.21C43.64 78.95 42.52 79.72 41.43 80.52C40.35 81.33 39.28 82.17 38.24 83.05C37.21 83.92 36.20 84.83 35.22 85.77C34.24 86.71 33.29 87.68 32.39 88.68C31.49 89.69 30.20 91.24 29.83 91.82C29.46 92.40 29.57 92.51 30.17 92.18Z"],"dot":["101","66","4.4"]}};

  function read(key) {
    try { return window.sessionStorage.getItem(key); } catch (e) { return null; }
  }
  function write(key, value) {
    try { window.sessionStorage.setItem(key, value); } catch (e) { /* private mode */ }
  }

  /* ------------------------------------------------------------- theme */
  var media = window.matchMedia ? window.matchMedia("(prefers-color-scheme: dark)") : null;
  var localTz = "UTC";
  try { localTz = Intl.DateTimeFormat().resolvedOptions().timeZone || "UTC"; } catch (e) { /* keep UTC */ }
  var savedTheme = read(STORE.theme);
  var mode = (savedTheme === "light" || savedTheme === "dark" || savedTheme === "scheduled") ? savedTheme : "system";
  var tz = read(STORE.tz) || localTz;
  try {
    var qs = new URLSearchParams(window.location.search);
    var qt = qs.get("theme");
    if (qt === "light" || qt === "dark" || qt === "scheduled" || qt === "system") mode = qt;
    if (qs.get("tz")) tz = qs.get("tz");
  } catch (e) { /* no query override */ }

  function hourInZone(zone) {
    try {
      var parts = new Intl.DateTimeFormat("en-US", { timeZone: zone, hourCycle: "h23", hour: "2-digit" }).formatToParts(new Date());
      for (var i = 0; i < parts.length; i += 1) {
        if (parts[i].type === "hour") return parseInt(parts[i].value, 10) % 24;
      }
    } catch (e) { /* fall through */ }
    return new Date().getHours();
  }
  function resolve() {
    if (mode === "light" || mode === "dark") return mode;
    if (mode === "scheduled") {
      var h = hourInZone(tz);
      return (h >= 7 && h < 19) ? "light" : "dark";
    }
    return (media && media.matches) ? "dark" : "light";
  }
  var resolved = resolve();
  root.dataset.theme = resolved;          /* set before first paint when loaded from <head> */
  root.dataset.themeMode = mode;

  function applyTheme() {
    resolved = resolve();
    root.dataset.theme = resolved;
    root.dataset.themeMode = mode;
    var inputs = document.querySelectorAll('input[name="theme-mode"]');
    for (var i = 0; i < inputs.length; i += 1) inputs[i].checked = (inputs[i].value === mode);
    var btn = document.getElementById("themeBtn");
    if (btn) btn.setAttribute("title", "Theme: " + mode + " (" + resolved + ")");
  }
  if (media) {
    if (media.addEventListener) media.addEventListener("change", function () { if (mode === "system") applyTheme(); });
    else if (media.addListener) media.addListener(function () { if (mode === "system") applyTheme(); });
  }
  window.setInterval(function () { if (mode === "scheduled") applyTheme(); }, 30000);

  /* ---------------------------------------------------------- language */
  var detected = "en";
  try {
    var first = (navigator.languages && navigator.languages[0]) || navigator.language || "en";
    if (/^zh/i.test(first)) detected = "zh";
  } catch (e) { /* keep en */ }
  var savedLang = read(STORE.lang);
  var lang = (savedLang === "zh" || savedLang === "en") ? savedLang : detected;

  function collectI18n() {
    var nodes = document.querySelectorAll("[data-zh]");
    for (var i = 0; i < nodes.length; i += 1) {
      var el = nodes[i];
      if (!el.hasAttribute("data-en")) el.setAttribute("data-en", el.innerHTML);
    }
  }
  function applyLang() {
    var nodes = document.querySelectorAll("[data-zh]");
    for (var i = 0; i < nodes.length; i += 1) {
      var el = nodes[i];
      el.innerHTML = lang === "zh" ? el.getAttribute("data-zh") : el.getAttribute("data-en");
    }
    root.lang = lang === "zh" ? "zh-CN" : "en";
    var btn = document.getElementById("langBtn");
    if (btn) {
      var label = btn.querySelector(".lang-label");
      if (label) label.textContent = lang === "zh" ? "EN" : "中文";
      btn.setAttribute("aria-pressed", lang === "zh" ? "true" : "false");
    }
    var toTop = document.getElementById("toTop");
    if (toTop) {
      var topLabel = lang === "zh" ? "返回顶部" : "Back to top";
      toTop.setAttribute("aria-label", topLabel);
      toTop.setAttribute("title", topLabel);
    }
    document.dispatchEvent(new CustomEvent("moonfly:lang", { detail: { lang: lang } }));
  }

  /* -------------------------------------------------------- logo marks */
  function logoSvg(kind) {
    var m = MARKS[kind] || MARKS.loop;
    var out = '<svg viewBox="0 0 120 120" aria-hidden="true" focusable="false">';
    for (var i = 0; i < m.paths.length; i += 1) out += '<path class="mark" d="' + m.paths[i] + '"/>';
    out += '<circle class="sun" cx="' + m.dot[0] + '" cy="' + m.dot[1] + '" r="' + m.dot[2] + '"/>';
    return out + "</svg>";
  }
  function pickLogo() {
    var kind = "loop";
    if (Math.random() < 0.02) kind = Math.random() < 0.5 ? "swift" : "wind";
    return kind;
  }
  function applyLogo(kind) {
    root.dataset.logoKind = kind;
    var slots = document.querySelectorAll("[data-logo]");
    var svg = logoSvg(kind);
    for (var i = 0; i < slots.length; i += 1) slots[i].innerHTML = svg;
  }

  /* ------------------------------------------------------------ guards */
  function installGuards() {
    document.addEventListener("keydown", function (e) {
      if ((e.ctrlKey || e.metaKey) && (e.key === "a" || e.key === "A" || e.key === "A")) {
        var tag = (e.target && e.target.tagName ? e.target.tagName : "").toLowerCase();
        if (tag === "input" || tag === "textarea" || (e.target && e.target.isContentEditable)) return;
        e.preventDefault();
        var pre = e.target && e.target.closest ? e.target.closest("pre") : null;
        if (pre) {
          var range = document.createRange();
          range.selectNodeContents(pre);
          var sel = window.getSelection();
          if (sel) { sel.removeAllRanges(); sel.addRange(range); }
        }
      }
    });
    document.addEventListener("dragstart", function (e) { e.preventDefault(); });
  }

  /* -------------------------------------------------------------- boot */
  function boot() {
    collectI18n();
    applyLang();
    applyTheme();
    applyLogo(pickLogo());

    var langBtn = document.getElementById("langBtn");
    if (langBtn) langBtn.addEventListener("click", function () {
      lang = lang === "zh" ? "en" : "zh";
      write(STORE.lang, lang);
      applyLang();
    });

    var themeBtn = document.getElementById("themeBtn");
    var menu = document.getElementById("themeMenu");
    if (themeBtn && menu) {
      themeBtn.addEventListener("click", function (e) {
        e.stopPropagation();
        var open = menu.hasAttribute("hidden");
        if (open) menu.removeAttribute("hidden"); else menu.setAttribute("hidden", "");
        themeBtn.setAttribute("aria-expanded", open ? "true" : "false");
      });
      menu.addEventListener("click", function (e) { e.stopPropagation(); });
      document.addEventListener("click", function () {
        if (!menu.hasAttribute("hidden")) { menu.setAttribute("hidden", ""); themeBtn.setAttribute("aria-expanded", "false"); }
      });
      document.addEventListener("keydown", function (e) {
        if (e.key === "Escape" && !menu.hasAttribute("hidden")) { menu.setAttribute("hidden", ""); themeBtn.setAttribute("aria-expanded", "false"); }
      });
      var radios = menu.querySelectorAll('input[name="theme-mode"]');
      for (var i = 0; i < radios.length; i += 1) {
        radios[i].addEventListener("change", function () {
          if (!this.checked) return;
          mode = this.value;
          write(STORE.theme, mode);
          applyTheme();
        });
      }
      var select = document.getElementById("tzSelect");
      if (select) {
        var zones = [];
        try { if (Intl.supportedValuesOf) zones = Intl.supportedValuesOf("timeZone"); } catch (e) { zones = []; }
        if (!zones.length) zones = ["UTC", "Asia/Shanghai", "Asia/Tokyo", "Europe/London", "Europe/Berlin", "America/New_York", "America/Los_Angeles"];
        if (zones.indexOf(tz) === -1) zones = [tz].concat(zones);
        for (var z = 0; z < zones.length; z += 1) {
          var opt = document.createElement("option");
          opt.value = zones[z]; opt.textContent = zones[z];
          select.appendChild(opt);
        }
        select.value = tz;
        select.addEventListener("change", function () {
          tz = select.value;
          write(STORE.tz, tz);
          applyTheme();
        });
      }
    }

    /* scrollbar thumb hidden at the top and nav surface past the hero */
    var nav = document.getElementById("nav");
    var hero = document.getElementById("hero") || document.querySelector(".hero");
    var toTop = document.getElementById("toTop");
    var toTopBar = toTop ? toTop.querySelector(".to-top-rail i") : null;
    var toTopFrom = hero ? Math.min(hero.offsetHeight * 0.5, 520) : 320;
    function onScroll() {
      var y = window.scrollY || window.pageYOffset || 0;
      root.classList.toggle("at-top", y <= 0);
      if (nav) {
        if (!hero) nav.classList.add("solid");
        else nav.classList.toggle("solid", y > hero.offsetHeight - 100);
      }
      if (toTop) {
        toTop.classList.toggle("show", y > toTopFrom);
        if (toTopBar) {
          var max = Math.max(1, document.documentElement.scrollHeight - window.innerHeight);
          var progress = Math.min(1, Math.max(0, y / max));
          toTopBar.style.transform = "scaleX(" + progress.toFixed(4) + ")";
        }
      }
    }
    if (toTop) toTop.addEventListener("click", function () {
      var calm = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
      window.scrollTo({ top: 0, behavior: calm ? "auto" : "smooth" });
    });
    window.addEventListener("scroll", onScroll, { passive: true });
    window.addEventListener("resize", onScroll);
    onScroll();

    var reduced = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
    var items = document.querySelectorAll(".reveal");
    if ("IntersectionObserver" in window && !reduced) {
      var io = new IntersectionObserver(function (entries) {
        for (var i = 0; i < entries.length; i += 1) {
          if (entries[i].isIntersecting) { entries[i].target.classList.add("in"); io.unobserve(entries[i].target); }
        }
      }, { threshold: 0.1, rootMargin: "0px 0px -6% 0px" });
      for (var j = 0; j < items.length; j += 1) io.observe(items[j]);
    } else {
      for (var k = 0; k < items.length; k += 1) items[k].classList.add("in");
    }

    installGuards();
  }

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", boot);
  else boot();
})();
