/** @type {import('tailwindcss').Config} */
import colors from 'tailwindcss/colors';

// Palette: graphite neutrals (zinc) + teal accent. Remapping slate/sky re-themes every view at once.
export default {
  content: [
    "./index.html",
    "./src/**/*.{js,ts,jsx,tsx}",
  ],
  theme: {
    extend: {
      colors: {
        slate: colors.zinc,
        sky: colors.teal,
        brand: colors.teal,
      }
    },
  },
  plugins: [],
}
