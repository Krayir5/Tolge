// Earth's real geography for the procedural planet: the seven continents (coarse coastlines),
// their best-known landforms (mountain ranges, plateaus, deserts, rainforests, ice sheets) and
// which continent a point is on. Rasterised once into lat/lon grids, then read with bilinear
// filtering, so the texture bake (textures/procedural.js) and the close-up terrain
// (terrain/earthTerrain.js) cost a few lookups per sample. Noise adds the detail on top.
//
// Coordinates are [lon, lat] in degrees. Direction convention (sphereDirections, main.js
// latLonDir): x = cos(lat) sin(lon), y = sin(lat), z = cos(lat) cos(lon).
// shortcut: coastlines are hand-traced at ~1–3° detail; swap in Natural Earth data if exact
// shorelines are ever needed.

const RAD = Math.PI / 180;

import { sites } from '../mission/sites.js';
// Spaceports sit right on real coasts, and the hand-traced coastlines are ~1–3° coarse, so a few
// fell in the sea. Each gets a small disc of guaranteed land (radius in degrees) around its pad.
const SITE_LAND_R = 1.0;

// ---------------------------------------------------------------- continents and their landmarks

export const CONTINENTS = [
  { id: 'europe', name: 'Avrupa', view: [10, 47],
    highlights: ['Alpler (Mont Blanc 4808 m)', 'İskandinav Dağları', 'Pireneler', 'Kafkaslar (Elbruz 5642 m)', 'Ilıman, bulutlu Atlantik iklimi'] },
  { id: 'asia', name: 'Asya', view: [86, 30],
    highlights: ['Himalayalar (Everest 8849 m)', 'Tibet Platosu (~4,5 km)', 'Gobi ve Arap çölleri', 'Sibirya taygası', 'Muson yağmurları'] },
  { id: 'africa', name: 'Afrika', view: [20, 5],
    highlights: ['Sahra Çölü', 'Kongo yağmur ormanı', 'Kilimanjaro (5895 m)', 'Etiyopya Yaylası', 'Atlas Dağları', 'Kalahari'] },
  { id: 'north_america', name: 'Kuzey Amerika', view: [-105, 42],
    highlights: ['Kayalık Dağlar', 'Grönland buz örtüsü', 'Mojave ve Sonora çölleri', 'Appalaşlar', 'Hudson Körfezi'] },
  { id: 'south_america', name: 'Güney Amerika', view: [-65, -15],
    highlights: ['And Dağları (Aconcagua 6961 m)', 'Amazon yağmur ormanı', 'Atacama Çölü (dünyanın en kurusu)', 'Patagonya rüzgârları'] },
  { id: 'oceania', name: 'Okyanusya', view: [134, -25],
    highlights: ['Avustralya çölü (Outback)', 'Uluru', 'Büyük Set Dağları', 'Yeni Gine yağmur ormanı', 'Yeni Zelanda Güney Alpleri'] },
  { id: 'antarctica', name: 'Antarktika', view: [40, -78],
    highlights: ['Buz örtüsü (ortalama ~2 km kalınlık)', 'Transantarktik Dağlar', 'Katabatik rüzgârlar', 'Dünyanın en soğuk yeri (−89 °C)'] },
];

// Land polygons per continent (even-odd fill; first continent listed wins where two overlap).
const LAND = {
  europe: [
    [[60, 68], [55, 68.5], [45, 68], [40, 66.5], [35, 69], [28, 71], [20, 70], [14, 68], [10, 64], [5, 62], [5, 58.5], [7, 58], [10.5, 59.5],
      [12, 56], [14, 55.5], [16, 56.5], [18.5, 59.5], [17.5, 62], [21.5, 65], [25, 65.5], [24.5, 64], [21, 61], [22, 60], [25, 60.3], [29, 60],
      [28, 59.5], [23.5, 59.2], [23.5, 58], [21, 57], [21, 56], [19.5, 54.5], [14, 54], [11, 54], [10, 55], [8.6, 57.1], [8, 54], [7, 53.5],
      [4.5, 52.5], [3, 51.3], [1.6, 50.9], [0, 49.5], [-1.5, 49.6], [-1.7, 48.7], [-4.7, 48.4], [-2.5, 47.3], [-1.2, 46], [-1.5, 43.4], [-4, 43.4],
      [-8, 43.7], [-9.3, 43], [-8.9, 41], [-9.5, 38.8], [-8.9, 37], [-6, 36.2], [-5.6, 36], [-2, 36.7], [0, 38.7], [0.5, 40.5], [3.2, 42],
      [3, 43.3], [6, 43], [8, 44], [9.5, 44], [10.5, 43], [12, 41.8], [15.5, 40], [16, 38], [17, 39], [17, 40.5], [18.5, 40.2], [16, 41.8],
      [13.5, 43.6], [12.3, 45.3], [13.7, 45.6], [15, 44.6], [17.5, 43], [19.5, 41.8], [19.3, 40.3], [21, 38.5], [22, 36.5], [23.2, 36.4], [23, 38],
      [24, 38.2], [22.6, 40.5], [24, 40.8], [26, 40.9], [26.5, 41.6], [28, 41.6], [29, 41.2], [28.2, 43.4], [28.6, 44.5], [30, 45.8], [31.5, 46.6],
      [33.5, 44.6], [36.5, 45.3], [38, 47], [39.5, 47], [38, 45], [37.5, 44.5], [40, 43.4], [48, 42], [47.5, 44], [46.7, 44.8], [49, 46.5],
      [51.5, 47], [53, 47], [53, 51], [55, 51], [59, 52], [59.5, 60]],
    [[-5.7, 50], [-3, 50.6], [1.4, 51.2], [1.7, 52.6], [0.3, 53.4], [-0.2, 54.5], [-1.6, 55.6], [-2.1, 57], [-1.8, 57.6], [-3.3, 58.6], [-5, 58.6],
      [-5.7, 57.5], [-6.2, 56.5], [-5.5, 55.4], [-4.8, 54.8], [-3.2, 54.5], [-3, 53.4], [-4.6, 53.3], [-4.2, 52.8], [-5.2, 51.8], [-3.5, 51.4]],
    [[-6, 52], [-6.1, 53.9], [-5.6, 54.6], [-7.2, 55.3], [-8.5, 54.8], [-10, 54.2], [-9.8, 53], [-10.4, 52], [-9.6, 51.6], [-8, 51.7]],
    [[-22.5, 63.9], [-19, 63.4], [-15, 64.3], [-13.6, 65.2], [-14.6, 66.3], [-17, 66.2], [-20, 66.1], [-22.5, 66.4], [-24.2, 65.5], [-22, 64.6]],
    [[12.4, 38], [15.6, 38.3], [15.1, 36.7], [12.5, 37.6]],
    [[8.2, 39], [9.6, 39.2], [9.8, 41], [9.4, 43], [8.6, 42.6], [8.4, 40.9]],
    [[52, 71.5], [55, 70.6], [58, 70.8], [60.5, 75], [68, 76.8], [64, 77], [56, 74.5], [53, 73]],
  ],
  asia: [
    [[60, 68], [59.5, 60], [59, 52], [55, 51], [51.5, 47], [49, 46.5], [46.7, 44.8], [47.5, 44], [40, 43.4], [37.5, 44.5], [36.5, 45.3],
      [33.5, 44.6], [30, 45.8], [28.6, 44.5], [28.2, 43.4], [29, 41.2], [26.5, 40.3], [26.2, 39.4], [27, 38], [27.3, 37], [28.5, 36.7],
      [30.5, 36.3], [32.5, 36.1], [34.5, 36.8], [36, 36.5], [35.8, 35], [35, 33], [34.3, 31.3], [32.5, 31.1], [32.6, 29.9], [34, 27.8],
      [35, 29.5], [35, 28], [36.5, 26], [38, 24], [39, 22], [40.5, 19], [42.5, 16], [43.3, 12.7], [45, 12.8], [48, 14], [52, 16], [55, 17.5],
      [57, 18.8], [58.5, 20.5], [59.8, 22.5], [58.5, 23.8], [56.4, 26.4], [56, 24.5], [54, 24], [51.5, 24.5], [51, 26], [50, 26.5],
      [48.5, 28.5], [48, 30], [50, 30], [51, 28], [54, 26.5], [56.4, 27], [57.5, 25.7], [61.5, 25.2], [66.5, 25.4], [68, 23.8], [70, 22.5],
      [72.8, 21], [73, 18], [73.5, 16], [74.5, 13], [76, 9.5], [77.5, 8], [78.2, 9], [79.8, 10.3], [80, 15], [81, 16.3], [83, 17.5],
      [86.5, 20], [87, 21.5], [89, 21.8], [91, 22.5], [92, 21], [94.3, 16], [95.5, 16], [97.5, 16.5], [98, 13], [98.5, 10], [98.3, 8],
      [100, 6.5], [100.4, 3.5], [101.5, 2.5], [103.5, 1.3], [104, 1.8], [103.4, 4], [102.5, 6], [101, 7], [100, 9], [99.2, 10.5], [100, 13.5],
      [100.9, 12.6], [102.5, 12], [103, 10.6], [104.8, 8.6], [106, 9.5], [107, 10.5], [109, 11.5], [109.3, 13.5], [108.5, 16], [106.5, 18],
      [106, 20], [108, 21.5], [110, 21], [111, 21.5], [113.5, 22.2], [116, 22.9], [118, 24.5], [119.5, 26], [120, 28], [122, 30], [121, 32],
      [120, 34.5], [119, 35], [120.5, 36.3], [122.5, 37], [121, 37.7], [119, 37.2], [118, 38], [117.5, 39], [119.5, 39.8], [121.5, 40.8],
      [122, 39.5], [121.3, 39], [123, 39.8], [125, 39.6], [125, 38], [126.5, 37], [126.5, 34.5], [129, 35.2], [129.5, 37], [128.5, 38.6],
      [127.5, 39.8], [129.5, 41], [130.7, 42.5], [132, 43.2], [135.5, 43.8], [138.5, 46.6], [140.5, 49.5], [140.5, 52], [141, 53], [137, 54],
      [135.5, 54.6], [138, 56], [142, 59], [145, 59.3], [149, 59.5], [152, 59], [155, 59.3], [156.5, 61.5], [160, 61.8], [163, 62.5],
      [161.5, 60], [163, 59.8], [156, 57], [156.5, 51], [158, 52], [160, 54], [162, 56], [163.5, 58], [165, 60], [170, 60], [173, 61.5],
      [177, 62.5], [179.9, 63], [179.9, 68.9], [176, 69.8], [170, 70], [160, 69.5], [152, 70.8], [145, 72], [140, 72.5], [130, 71],
      [128, 72.5], [118, 73.5], [112, 73.8], [110, 76.5], [104, 77.7], [98, 76], [89, 75.5], [80, 73.5], [80, 72], [72.5, 72.8], [72.5, 68],
      [68, 68.5], [66, 69.5], [68, 71], [67, 73], [60, 69.8]],
    [[-179.9, 65], [-172, 64.5], [-169.5, 66], [-172, 67], [-179.9, 69]],
    [[130.9, 34], [132.5, 35.5], [135, 35.7], [136, 36.8], [137, 37.5], [139, 38], [140, 40.5], [141.5, 41.4], [142, 39.5], [141, 38.3],
      [141, 36.8], [140.8, 35.7], [139.8, 34.9], [138.8, 34.6], [137, 34.6], [135.2, 33.7], [133.5, 34.3], [132, 33.9]],
    [[129.7, 33.6], [131.3, 33.9], [131.9, 32.5], [131, 31.2], [130.2, 31.3], [129.8, 32.7]],
    [[140, 41.5], [141.3, 42.5], [143.3, 42], [145.6, 43.3], [144.5, 44], [141.7, 45.4], [141.5, 44], [140, 43.2]],
    [[142, 46], [143.5, 46.5], [142.8, 49], [143.3, 52], [142.7, 54.3], [142, 53.5], [142, 50.5], [141.8, 48]],
    [[120.1, 23], [121, 22], [121.9, 24.5], [121.5, 25.3], [120.9, 24.8]],
    [[108.6, 19.2], [110.6, 20.1], [111, 19.6], [109.6, 18.2]],
    [[79.8, 8], [80.2, 9.8], [81.9, 7.4], [81.6, 6.3], [80.4, 6]],
    [[120, 18.5], [122.2, 18.5], [122, 16.2], [121.6, 14.2], [124, 13], [123.3, 12.6], [120.6, 13.8], [120.3, 16]],
    [[122, 7], [124, 8], [126, 9.3], [126.6, 7], [125.6, 5.6], [124, 6.4]],
    [[109, 1.5], [109.7, 2], [111.5, 2.6], [113.1, 3.2], [115, 5], [116.8, 7], [117.7, 6], [119.2, 5.1], [118.2, 4.3], [117.8, 1], [118.9, 0.9],
      [117.6, -0.6], [116.5, -2.5], [116, -3.9], [114.5, -3.6], [111.7, -3], [110.2, -2.9], [110, -1.3], [109, -0.2]],
    [[95.2, 5.6], [97.5, 5.2], [100.3, 2.4], [103, 0.4], [104.3, -1], [106, -3], [106, -5.9], [104.6, -5.9], [102.3, -4], [100.3, -0.8],
      [98.7, 1.7], [96.5, 3.8]],
    [[105.2, -6.8], [106.5, -6], [108.3, -6.3], [110.5, -6.9], [112.6, -6.9], [114.5, -7.8], [114.4, -8.7], [111, -8.2], [108, -7.8], [106.4, -7.4]],
    [[119.4, -5.5], [119.9, -3.5], [118.8, -2.8], [119.8, 0], [120.8, 1.3], [123, 0.9], [125, 1.6], [124.5, 0.4], [121.2, 0.5], [120.9, -1.2],
      [122.9, -0.9], [121.8, -1.8], [123.4, -4.2], [122, -4.8], [120.4, -2.9], [120.4, -5.5]],
  ],
  africa: [
    [[-5.9, 35.8], [-2, 35.1], [1, 36.5], [5, 36.8], [9.8, 37.3], [11, 37], [10.2, 36], [11, 35.2], [10, 34.2], [11.5, 33.1], [15, 32.3],
      [15.5, 31], [19, 30.3], [20, 31], [20, 32.2], [22, 32.9], [25, 31.8], [29, 30.9], [32.3, 31.3], [32.5, 29.9], [33.5, 28], [34.5, 26],
      [35.6, 23.5], [37, 21], [37.3, 18.5], [38.6, 17.5], [39.6, 15.5], [41.5, 13.8], [43.3, 11.8], [44.5, 10.4], [47, 11.1], [51.2, 11.9],
      [51, 10.4], [49.6, 7], [48, 4.5], [46, 2], [43, -0.9], [41, -2.2], [39.3, -5], [39.5, -8], [40.5, -10.5], [40.6, -14.5], [39, -17],
      [35.5, -21], [35.5, -24], [32.8, -25.9], [32.7, -28.5], [31, -30], [28, -32.8], [25.5, -34], [22, -34.2], [20, -34.8], [18.4, -34.2],
      [18.2, -31.5], [16.5, -28.6], [15.2, -26.5], [14.5, -22.5], [12, -18], [11.8, -16], [13.5, -12.5], [13.2, -9], [12.2, -6], [12, -5],
      [9.8, -2.5], [9.3, 0.5], [9.7, 4], [8.5, 4.6], [6, 4.3], [4.5, 6.3], [2, 6.3], [-1, 5.1], [-4, 5.2], [-7.5, 4.4], [-9.5, 5.6],
      [-11.5, 6.9], [-13.3, 9], [-15, 10.9], [-16.7, 12.5], [-17.4, 14.7], [-16.5, 16.5], [-16.2, 19.5], [-17, 21], [-15.5, 24], [-14.5, 26.2],
      [-13, 27.8], [-10, 29.5], [-9.7, 31], [-8.5, 33.3], [-6.8, 34.1]],
    [[49.3, -12], [50.5, -15.5], [49.4, -17.5], [48, -21], [47, -24.8], [45, -25.5], [43.6, -23], [43.3, -21.5], [44.4, -18], [44, -17],
      [46.5, -15.7], [48, -13.5]],
  ],
  north_america: [
    [[-168, 65.5], [-165, 68], [-162, 70], [-156, 71.5], [-140, 69.6], [-128, 70], [-115, 68], [-100, 68], [-95, 72], [-90, 74], [-80, 73.5],
      [-75, 72], [-68, 70], [-64, 66.5], [-62, 60], [-61, 56], [-56, 52], [-60, 47], [-66, 44], [-70, 42], [-74, 40.5], [-76, 37], [-75.5, 35],
      [-81, 31], [-80, 25.5], [-82, 27], [-83, 29.5], [-85, 30], [-89, 30], [-94, 29.5], [-97, 27], [-97.5, 22], [-96, 19], [-91, 18.5],
      [-90.5, 21], [-87, 21.5], [-88, 16], [-83.5, 15], [-83.5, 11], [-81, 9], [-77.5, 9], [-77.3, 7.6], [-80, 7.3], [-83, 8.5], [-86, 11],
      [-88, 13], [-92, 14.5], [-95, 16], [-98, 16], [-105, 19.5], [-106, 23], [-109, 24], [-112, 29], [-114.5, 31], [-113, 29], [-110, 23],
      [-112, 25], [-114, 28], [-117, 32.5], [-120.5, 34.5], [-122.5, 37.5], [-124, 40], [-124.5, 43], [-124, 46.5], [-123, 48.5], [-127, 50.5],
      [-130, 54.5], [-133, 57.5], [-137, 59], [-141, 60], [-146, 61], [-151, 59.5], [-154, 57.5], [-158, 56], [-163, 55], [-158, 58], [-162, 60],
      [-165, 62.5], [-164.5, 64.5]],
    [[-73, 78], [-66, 81], [-45, 83], [-25, 83], [-18, 80], [-20, 75], [-22, 70], [-30, 68], [-40, 65], [-43, 60], [-49, 61], [-53, 66],
      [-55, 70], [-58, 76], [-68, 77]],
    [[-90, 76.5], [-80, 76.2], [-75, 78.5], [-62, 82], [-70, 83], [-90, 81.5], [-95, 78]],
    [[-125, 72], [-115, 73.5], [-100, 75], [-95, 76], [-100, 78], [-110, 77], [-120, 76], [-123, 74]],
    [[-59.3, 47.6], [-55.9, 51.6], [-55.4, 49.5], [-53, 46.7], [-55.8, 47]],
    [[-84.9, 21.9], [-82, 22.7], [-79.3, 22.4], [-77.3, 21.3], [-74.2, 20.2], [-75.5, 19.9], [-77.7, 19.9], [-79.5, 21.5], [-82, 21.6]],
    [[-74.4, 18.4], [-72.8, 19.9], [-70, 19.7], [-68.4, 18.6], [-71, 18], [-74.3, 18]],
  ],
  south_america: [
    [[-77.3, 7.6], [-77, 9], [-75, 11], [-72, 12], [-68, 11], [-63, 10.7], [-61, 10], [-58, 7], [-53, 5.5], [-51, 4], [-50, 1], [-48, -1],
      [-44, -2.5], [-40, -3], [-35, -5.5], [-35, -9], [-37, -12], [-39, -15], [-39.5, -19], [-41, -22], [-44, -23], [-48, -26], [-48.5, -28.5],
      [-51, -31], [-53, -34], [-57.5, -35], [-57, -38], [-62, -39], [-65, -41], [-64, -43], [-67, -46], [-66, -48], [-69, -51], [-68.5, -53],
      [-66, -55], [-70, -55], [-74, -52], [-75.5, -48], [-74, -44], [-73.5, -40], [-73, -36], [-71.5, -31], [-71, -27], [-70.5, -22],
      [-70.3, -18], [-75, -15], [-77, -12], [-79, -8], [-81, -5.5], [-80, -2], [-80, 1], [-78.5, 2.5], [-77.5, 4]],
  ],
  oceania: [
    [[113.5, -22], [114, -26], [115, -30], [115, -34], [118, -35], [121, -33.8], [124, -33], [126, -32.3], [129, -31.7], [131.5, -31.5],
      [134, -32.8], [135.6, -34.8], [137.5, -33], [138, -35.6], [140, -37.5], [143.5, -38.8], [146.5, -39], [150, -37.5], [151.2, -33.8],
      [153, -31], [153.5, -28], [153, -25], [151, -23.5], [149, -21], [146.3, -19], [145.4, -16], [145.3, -14.8], [143.5, -14], [142.5, -10.7],
      [141.5, -13], [141.6, -17], [140, -17.7], [137.5, -16], [136.5, -12], [132.5, -11.5], [130, -12.8], [129, -14.9], [126.8, -14],
      [124.5, -16.4], [122.2, -18], [121, -19.6], [117, -20.6], [114.2, -21.8]],
    [[144.6, -40.7], [148.3, -40.9], [148, -43.2], [146, -43.6], [144.7, -41.5]],
    [[131, -1.5], [134, -0.9], [138, -1.7], [141, -2.6], [145.8, -4.8], [147.5, -6], [147.8, -8], [150, -10.5], [146, -8.2], [143.5, -9],
      [142.5, -9.3], [140, -8.1], [138.5, -8.3], [137.8, -5.3], [135, -4.4], [132.8, -4], [132, -2.8]],
    [[172.7, -34.5], [174.5, -36], [175.9, -37.3], [178.5, -37.7], [177.9, -39.1], [176.9, -39.6], [175.2, -41.6], [174.6, -41.3], [175, -39.8],
      [173.8, -39.2], [174.6, -37.5]],
    [[172.7, -40.5], [174.3, -41.7], [173, -43.5], [171.2, -44.5], [170.6, -45.9], [169, -46.6], [166.5, -46], [167, -45], [168.5, -44],
      [170.8, -42.7], [172, -41.4]],
  ],
  antarctica: [
    [[-180, -90], [-180, -78], [-160, -77], [-150, -76], [-140, -75], [-130, -74], [-120, -73.5], [-100, -73], [-90, -73], [-80, -73],
      [-75, -71], [-68, -67], [-63, -64.5], [-57, -63.3], [-58, -65], [-62, -68], [-62, -72], [-60, -75], [-50, -78], [-40, -78], [-30, -76],
      [-20, -73.5], [-10, -71], [0, -70], [10, -70], [20, -69.8], [30, -69.5], [40, -68.5], [50, -67], [60, -67.3], [70, -68], [75, -69.5],
      [80, -67], [90, -66.5], [100, -66], [110, -66.3], [120, -66.5], [130, -66], [140, -66.5], [150, -68], [160, -70], [165, -71], [170, -72],
      [170, -75], [165, -77], [167, -78], [180, -78], [180, -90]],
  ],
};

// Inland seas cut out of the land.
const WATER = [
  [[-95, 59], [-94, 61], [-91, 63.5], [-86, 64.2], [-84, 66.5], [-82, 64.5], [-77, 62.5], [-78, 58], [-77, 55.5], [-79.5, 51.5], [-82, 52.8],
    [-85, 55.3], [-89, 57], [-93, 58.6]], // Hudson Körfezi
  [[27.7, 42.5], [28.5, 44.3], [30.3, 46.2], [33.5, 46.1], [32.5, 45.3], [33.5, 44.5], [35.5, 45.1], [36.6, 45.3], [38.5, 47.1], [39.3, 47],
    [37.3, 45], [38, 44.4], [40, 43.3], [41.6, 41.6], [39, 41], [36, 41.7], [33, 42], [31, 41.2], [29.1, 41.2]], // Karadeniz
  [[47, 43], [47.8, 45.6], [49.5, 46.6], [52, 46.6], [53.2, 45.3], [51.3, 44.4], [52.6, 42], [53.6, 40.5], [53.9, 37.3], [51, 36.8], [49, 37.6],
    [49.4, 40.2], [48, 42]], // Hazar Denizi
  [[-92, 46.7], [-84.5, 46.5], [-82.5, 45.3], [-79.8, 43.3], [-76.5, 43.6], [-79, 42.8], [-83.5, 41.7], [-82.5, 43], [-84.5, 45.8],
    [-87.5, 41.7], [-87.8, 44.5], [-85.5, 46.2], [-88.5, 47.4]], // Büyük Göller (kaba)
];

// Landforms. Ranges: polyline, half-width [deg], height 0..1. Areas: ellipse centre, radii [deg].
const RANGES = [
  { name: 'Himalayalar', pts: [[73, 35.5], [77, 34], [81, 30.5], [85, 28], [88, 27.8], [92, 28], [95, 29]], w: 1.6, h: 1 },
  { name: 'Karakurum ve Pamir', pts: [[67, 35], [71, 36.5], [75, 37]], w: 1.4, h: 0.8 },
  { name: 'Tanrı Dağları', pts: [[70, 41], [78, 42], [86, 43]], w: 1.4, h: 0.6 },
  { name: 'Kafkaslar', pts: [[37.5, 44], [42, 43], [46, 41.8], [49, 40.8]], w: 0.8, h: 0.6 },
  { name: 'Toroslar ve Zagros', pts: [[30, 37], [36, 37.5], [42, 37.5], [46, 35], [50, 32], [55, 28.5]], w: 1, h: 0.4 },
  { name: 'Alpler', pts: [[6, 44], [7, 45.8], [9, 46.4], [11, 46.8], [13.5, 47.1], [16, 47.5]], w: 0.8, h: 0.45 },
  { name: 'Pireneler', pts: [[-1.8, 43], [2.8, 42.5]], w: 0.6, h: 0.4 },
  { name: 'Karpatlar', pts: [[18, 49.4], [22, 49], [25, 47.7], [26, 45.6], [23, 45.4]], w: 0.8, h: 0.3 },
  { name: 'İskandinav Dağları', pts: [[6, 59], [9, 62], [13, 65.5], [18, 68.5], [22, 70]], w: 1.4, h: 0.35 },
  { name: 'Ural Dağları', pts: [[59, 51], [59.5, 56], [59.5, 62], [62, 66], [66, 68.5]], w: 1.1, h: 0.25 },
  { name: 'Atlas Dağları', pts: [[-9, 30.5], [-5, 32], [0, 33.5], [5, 35], [9, 35.7]], w: 1.1, h: 0.4 },
  { name: 'Drakensberg', pts: [[27, -32], [29, -29.5], [30.5, -27]], w: 1, h: 0.35 },
  { name: 'Kayalık Dağlar', pts: [[-150, 62], [-140, 61], [-128, 57], [-120, 52], [-114, 47], [-110, 43], [-106, 39], [-106, 35]], w: 2.4, h: 0.55 },
  { name: 'Sierra Nevada ve Kaskadlar', pts: [[-122, 49], [-121.5, 44], [-120, 38], [-118, 36]], w: 0.9, h: 0.45 },
  { name: 'Sierra Madre', pts: [[-108, 28], [-104, 23], [-99, 19], [-97, 17]], w: 1.4, h: 0.4 },
  { name: 'Appalaşlar', pts: [[-84, 34], [-80, 37], [-77, 40], [-73, 43], [-69, 46]], w: 1.4, h: 0.22 },
  { name: 'And Dağları', pts: [[-79, 7], [-77, 0], [-78, -5], [-75, -14], [-69, -18], [-68, -24], [-70, -33], [-71.5, -40], [-73, -48], [-72, -53]], w: 1.5, h: 0.7 },
  { name: 'Büyük Set Dağları', pts: [[145.5, -16], [147, -21], [150, -27], [150.5, -31], [149, -36], [146.5, -37.5]], w: 1.4, h: 0.28 },
  { name: 'Güney Alpleri', pts: [[167.5, -45.5], [169.5, -44], [171.5, -43], [173, -42]], w: 0.6, h: 0.5 },
  { name: 'Transantarktik Dağlar', pts: [[160, -76], [165, -80], [179.9, -85]], w: 2, h: 0.5 },
  { name: 'Transantarktik Dağlar', pts: [[-179.9, -85], [-150, -86], [-100, -85]], w: 2, h: 0.5 },
];
const PEAKS = [ // single volcanoes and rocks: centre [lon, lat], radius [deg], height
  { name: 'Kilimanjaro', at: [37.35, -3.07], r: 0.7, h: 0.9 },
  { name: 'Uluru', at: [131.04, -25.34], r: 0.25, h: 0.05 },
];
const PLATEAUS = [ // flat high ground: ellipse, height
  { name: 'Tibet Platosu', at: [87, 33], r: [11, 4.2], h: 0.7 },
  { name: 'Etiyopya Yaylası', at: [39, 10], r: [3.5, 4.5], h: 0.4 },
  { name: 'Altiplano', at: [-68, -18], r: [3, 5], h: 0.55 },
  { name: 'Anadolu Platosu', at: [34, 39], r: [6, 2], h: 0.15 },
  { name: 'Grönland buz örtüsü', at: [-41, 73], r: [11, 9], h: 0.35, ice: 1 },
  { name: 'İran Platosu', at: [56, 32], r: [8, 4], h: 0.18 },
];
const DESERTS = [ // dryness 0..1
  { name: 'Sahra Çölü', at: [14, 23], r: [23, 7.5], d: 1 },
  { name: 'Arap Çölü', at: [47, 23], r: [8, 6], d: 1 },
  { name: 'Thar Çölü', at: [71, 27], r: [3, 3], d: 0.8 },
  { name: 'Gobi Çölü', at: [105, 43], r: [10, 4], d: 0.85 },
  { name: 'Taklamakan Çölü', at: [83, 39], r: [6, 2.2], d: 1 },
  { name: 'Karakum Çölü', at: [60, 40], r: [6, 3], d: 0.85 },
  { name: 'Avustralya çölü (Outback)', at: [130, -25], r: [13, 7], d: 0.95 },
  { name: 'Kalahari ve Namib', at: [19, -23], r: [6, 5], d: 0.85 },
  { name: 'Atacama Çölü', at: [-69.5, -23], r: [1.4, 5], d: 1 },
  { name: 'Mojave ve Sonora çölleri', at: [-113, 33], r: [5, 5], d: 0.9 },
  { name: 'Patagonya bozkırı', at: [-69, -45], r: [3, 5], d: 0.5 },
];
const FORESTS = [ // wetness 0..1
  { name: 'Amazon yağmur ormanı', at: [-62, -5], r: [16, 10], w: 1 },
  { name: 'Brezilya ormanları ve Cerrado', at: [-46, -16], r: [9, 10], w: 0.5 },
  { name: 'Kongo yağmur ormanı', at: [21, 0], r: [9, 5], w: 1 },
  { name: 'Güneydoğu Asya yağmur ormanları', at: [110, 0], r: [15, 8], w: 1 },
  { name: 'Yeni Gine yağmur ormanı', at: [143, -5], r: [6, 3], w: 1 },
  { name: 'Orta Amerika ormanları', at: [-86, 12], r: [5, 4], w: 0.6 },
  { name: 'Gine Körfezi ormanları', at: [-5, 7], r: [8, 2.5], w: 0.6 },
  { name: 'Bengal ve muson kuşağı', at: [90, 24], r: [6, 4], w: 0.6 },
  { name: 'Doğu Amerika ormanları', at: [-82, 38], r: [8, 7], w: 0.4 },
  { name: 'Batı Avrupa', at: [5, 50], r: [12, 6], w: 0.4 },
  { name: 'Sibirya taygası', at: [100, 60], r: [40, 8], w: 0.35 },
  { name: 'Kanada ormanları', at: [-95, 55], r: [30, 6], w: 0.35 },
];

// ---------------------------------------------------------------- rasterisation

const LW = 1440, LH = 720; // land grid: 0.25°
const FW = 720, FH = 360; // feature grids: 0.5°

// Even-odd scanline fill of a [lon, lat] polygon into a W×H grid (cell centres), calling
// set(index) for every cell inside.
function fillPolygon(poly, W, H, set) {
  const n = poly.length;
  for (let j = 0; j < H; j++) {
    const lat = 90 - ((j + 0.5) / H) * 180, xs = [];
    for (let k = 0; k < n; k++) {
      const [x0, y0] = poly[k], [x1, y1] = poly[(k + 1) % n];
      if ((y0 <= lat) !== (y1 <= lat)) xs.push(x0 + ((lat - y0) / (y1 - y0)) * (x1 - x0));
    }
    xs.sort((a, b) => a - b);
    for (let k = 0; k + 1 < xs.length; k += 2) {
      const i0 = Math.ceil(((xs[k] + 180) / 360) * W - 0.5), i1 = Math.floor(((xs[k + 1] + 180) / 360) * W - 0.5);
      for (let i = Math.max(i0, 0); i <= Math.min(i1, W - 1); i++) set(j * W + i);
    }
  }
}

// Marks every land-grid cell within r degrees (great-circle, small-angle) of lat/lon as land; the
// continent grid is left alone (continentAt finds the nearest coast).
function stampDisc(land, lat, lon, r) {
  const cl = Math.max(Math.cos(lat * RAD), 0.05);
  for (let j = 0; j < LH; j++) {
    const la = 90 - ((j + 0.5) / LH) * 180;
    if (Math.abs(la - lat) > r) continue;
    for (let i = 0; i < LW; i++) {
      let dl = -180 + ((i + 0.5) / LW) * 360 - lon;
      dl -= 360 * Math.round(dl / 360);
      if (Math.hypot(dl * cl, la - lat) <= r) land[j * LW + i] = 1;
    }
  }
}

// Separable box blur (radius r cells, wraps in longitude), twice for a smooth falloff.
function blur(src, W, H, r) {
  let a = src;
  for (let pass = 0; pass < 2; pass++) {
    const b = new Float32Array(W * H);
    for (let j = 0; j < H; j++) {
      let s = 0;
      for (let k = -r; k <= r; k++) s += a[j * W + ((k + W) % W)];
      for (let i = 0; i < W; i++) {
        b[j * W + i] = s / (2 * r + 1);
        s += a[j * W + ((i + r + 1) % W)] - a[j * W + ((i - r + W) % W)];
      }
    }
    const c = new Float32Array(W * H);
    for (let i = 0; i < W; i++) {
      for (let j = 0; j < H; j++) {
        let s = 0, n = 0;
        for (let k = Math.max(0, j - r); k <= Math.min(H - 1, j + r); k++) {
          s += b[k * W + i];
          n++;
        }
        c[j * W + i] = s / n;
      }
    }
    a = c;
  }
  return a;
}

// Angular distance between two [lon, lat] points in degrees (small-angle, longitude scaled by cos lat).
const wrap = (d) => ((d + 540) % 360) - 180;
const degDist = (lon, lat, lon0, lat0) => Math.hypot(wrap(lon - lon0) * Math.cos(lat * RAD), lat - lat0);
function segDist(lon, lat, a, b) {
  const c = Math.cos(lat * RAD);
  const px = wrap(lon - a[0]) * c, py = lat - a[1];
  const bx = wrap(b[0] - a[0]) * c, by = b[1] - a[1];
  const t = Math.max(0, Math.min(1, (px * bx + py * by) / (bx * bx + by * by || 1)));
  return Math.hypot(px - t * bx, py - t * by);
}
const ellDist = (lon, lat, a) => Math.hypot(wrap(lon - a.at[0]) / a.r[0], (lat - a.at[1]) / a.r[1]);
const rangeDist = (lon, lat, r) => {
  let d = Infinity;
  for (let s = 0; s + 1 < r.pts.length; s++) d = Math.min(d, segDist(lon, lat, r.pts[s], r.pts[s + 1]));
  return d;
};
const smooth = (x) => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x));

let GRIDS = null;
function build() {
  const land = new Float32Array(LW * LH), cont = new Uint8Array(LW * LH), inside = new Uint8Array(LW * LH);
  CONTINENTS.forEach((c, ci) => {
    for (const poly of LAND[c.id]) {
      inside.fill(0);
      fillPolygon(poly, LW, LH, (k) => (inside[k] ^= 1));
      for (let k = 0; k < inside.length; k++) {
        if (!inside[k]) continue;
        land[k] = 1;
        if (!cont[k]) cont[k] = ci + 1;
      }
    }
  });
  for (const poly of WATER) fillPolygon(poly, LW, LH, (k) => { land[k] = 0; cont[k] = 0; });
  for (const st of sites) stampDisc(land, st.lat, st.lon, SITE_LAND_R);
  const shore = blur(land, LW, LH, 2); // ~0.5° soft coastline
  const wide = blur(land, LW, LH, 10); // ~2.5°: shelves and inland height

  const mount = new Float32Array(FW * FH), dry = new Float32Array(FW * FH), wet = new Float32Array(FW * FH), ice = new Float32Array(FW * FH);
  for (let j = 0; j < FH; j++) {
    const lat = 90 - ((j + 0.5) / FH) * 180;
    for (let i = 0; i < FW; i++) {
      const lon = -180 + ((i + 0.5) / FW) * 360, k = j * FW + i;
      let m = 0, ic = 0;
      for (const r of RANGES) m = Math.max(m, r.h * smooth(1 - rangeDist(lon, lat, r) / (r.w * 1.4)));
      for (const p of PEAKS) m = Math.max(m, p.h * smooth(1 - degDist(lon, lat, ...p.at) / p.r));
      for (const p of PLATEAUS) {
        const f = smooth((1 - ellDist(lon, lat, p)) * 2); // steep edge, flat top
        m = Math.max(m, p.h * f);
        if (p.ice) ic = Math.max(ic, p.ice * f);
      }
      // Antarctic ice sheet: rises inland to ~3 km toward the pole.
      m = Math.max(m, 0.45 * smooth((-lat - 66) / 14));
      ic = Math.max(ic, smooth((-lat - 62) / 3));
      const area = (list, key) => list.reduce((v, a) => Math.max(v, a[key] * smooth((1 - ellDist(lon, lat, a)) * 1.6)), 0);
      mount[k] = m;
      dry[k] = area(DESERTS, 'd');
      wet[k] = area(FORESTS, 'w');
      ice[k] = ic;
    }
  }
  GRIDS = { land, cont, shore, wide, mount, dry, wet, ice };
  return GRIDS;
}
const grids = () => GRIDS || build();

// Bilinear lookup at (lon, lat) in a grid of W×H cell centres (wraps in longitude).
function bilinear(g, W, H, lon, lat) {
  const x = ((lon + 180) / 360) * W - 0.5, y = ((90 - lat) / 180) * H - 0.5;
  const i0 = Math.floor(x), j0 = Math.max(0, Math.min(H - 1, Math.floor(y))), j1 = Math.min(H - 1, j0 + 1);
  const fx = x - i0, fy = Math.max(0, Math.min(1, y - j0));
  const a = ((i0 % W) + W) % W, b = (a + 1) % W;
  const top = g[j0 * W + a] * (1 - fx) + g[j0 * W + b] * fx, bot = g[j1 * W + a] * (1 - fx) + g[j1 * W + b] * fx;
  return top * (1 - fy) + bot * fy;
}

export const dirToLatLon = (x, y, z) => [Math.atan2(x, z) / RAD, Math.asin(Math.max(-1, Math.min(1, y))) / RAD];
export const latLonToDir = (lat, lon) => [Math.cos(lat * RAD) * Math.sin(lon * RAD), Math.sin(lat * RAD), Math.cos(lat * RAD) * Math.cos(lon * RAD)];

// Geography at a unit direction: { shore (0 sea .. 1 land, 0.5 = coast), wide (same, smoothed
// over ~2.5°), mount (0..1 relief), dry, wet, ice (0..1) }.
export function geoAt(x, y, z) {
  const G = grids(), [lon, lat] = dirToLatLon(x, y, z);
  return {
    shore: bilinear(G.shore, LW, LH, lon, lat),
    wide: bilinear(G.wide, LW, LH, lon, lat),
    mount: bilinear(G.mount, FW, FH, lon, lat),
    dry: bilinear(G.dry, FW, FH, lon, lat),
    wet: bilinear(G.wet, FW, FH, lon, lat),
    ice: bilinear(G.ice, FW, FH, lon, lat),
  };
}

// Continent (CONTINENTS entry) under a lat/lon, or the nearest one within ~3° of a coast; null at sea.
export function continentAt(lat, lon) {
  const G = grids();
  const cell = (la, lo) => {
    const i = Math.floor(((((lo + 180) % 360) + 360) % 360) / 360 * LW) % LW;
    const j = Math.min(LH - 1, Math.max(0, Math.floor(((90 - la) / 180) * LH)));
    return G.cont[j * LW + i];
  };
  let c = cell(lat, lon);
  for (let r = 1; !c && r <= 12; r++) {
    for (let k = 0; k < 8 && !c; k++) c = cell(lat + r * 0.25 * Math.sin((k * Math.PI) / 4), lon + r * 0.25 * Math.cos((k * Math.PI) / 4));
  }
  return c ? CONTINENTS[c - 1] : null;
}

// Named landforms at a point (within their own extent), most prominent first.
// kind: mountain | plateau | ice | desert | forest | polar.
export function featuresAt(lat, lon) {
  const out = [];
  for (const r of RANGES) {
    const d = rangeDist(lon, lat, r);
    if (d < r.w * 1.3) out.push({ name: r.name, kind: 'mountain', score: 2 - d / r.w });
  }
  for (const p of PEAKS) if (degDist(lon, lat, ...p.at) < p.r * 2) out.push({ name: p.name, kind: 'mountain', score: 3 });
  for (const p of PLATEAUS) if (ellDist(lon, lat, p) < 1) out.push({ name: p.name, kind: p.ice ? 'ice' : 'plateau', score: 1.8 - ellDist(lon, lat, p) });
  for (const a of DESERTS) if (ellDist(lon, lat, a) < 1) out.push({ name: a.name, kind: 'desert', score: 1.5 - ellDist(lon, lat, a) });
  for (const a of FORESTS) if (ellDist(lon, lat, a) < 1) out.push({ name: a.name, kind: 'forest', score: 1 - ellDist(lon, lat, a) });
  if (lat < -66) out.push({ name: 'Antarktika buz örtüsü', kind: 'ice', score: 2 });
  else if (lat > 66) out.push({ name: 'Kuzey kutup dairesi', kind: 'polar', score: 0.5 });
  return out.sort((a, b) => b.score - a.score);
}
