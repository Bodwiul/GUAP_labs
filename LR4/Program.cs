using System.IO;
using System.Collections.Generic;
using System.Drawing;
using System.Windows.Forms;
using System.Text.Json;
using System.Globalization;

namespace Chetire
{
    public class DepthMap
    {
        public int Height;
        public int Width;
        public double[] Data = Array.Empty<double>();
        public static bool IsValid(double d)
        {
            return d != 0 && !double.IsNaN(d) && !double.IsInfinity(d);
        }

        public static DepthMap Load(string path)
        {
            byte[] b = File.ReadAllBytes(path);
            long len = b.Length;

            int h = 0, w = 0, headerSize = 0;

            bool Try(long hh, long ww, int hs)
            {
                if (hh <= 0 || ww <= 0 ||
                    hh > 100000 || ww > 100000)
                    return false;

                if (hs + 8L * hh * ww != len)
                    return false;

                h = (int)hh;
                w = (int)ww;
                headerSize = hs;

                return true;
            }

            bool ok =
                len >= 8 &&
                Try(BitConverter.ToInt32(b, 0),
                    BitConverter.ToInt32(b, 4), 8)
                ||
                len >= 16 &&
                Try(BitConverter.ToInt64(b, 0),
                    BitConverter.ToInt64(b, 8), 16)
                ||
                len >= 16 &&
                Try((long)BitConverter.ToDouble(b, 0),
                    (long)BitConverter.ToDouble(b, 8), 16);

            if (!ok)
                throw new InvalidDataException(
                    "Не удалось определить формат карты глубины."
                );

            var dm = new DepthMap
            {
                Height = h,
                Width = w,
                Data = new double[h * w]
            };

            Buffer.BlockCopy(
                b, headerSize,
                dm.Data, 0,
                8 * h * w
            );

            return dm;
        }

        public (double min, double max) Range()
        {
            double mn = double.MaxValue;
            double mx = double.MinValue;

            foreach (double d in Data)
            {
                if (IsValid(d))
                {
                    mn = Math.Min(mn, d);
                    mx = Math.Max(mx, d);
                }
            }

            return mn > mx ? (0, 1) : (mn, mx);
        }

        public DepthMap FillHoles(int maxGap = 10, double maxDiffFraction = 0.2)
        {
            var (mn, mx) = Range();
            double maxDiff = (mx - mn) * maxDiffFraction;

            var res = (double[])Data.Clone();

            void Bridge(int count, Func<int, int> idx)
            {
                int k = 0;

                while (k < count)
                {
                    if (IsValid(Data[idx(k)]))
                    {
                        k++;
                        continue;
                    }

                    int start = k;

                    while (k < count && !IsValid(Data[idx(k)]))
                        k++;

                    int len = k - start;

                    if (start > 0 && k < count && len <= maxGap)
                    {
                        double a = Data[idx(start - 1)];
                        double b = Data[idx(k)];

                        if (Math.Abs(a - b) <= maxDiff)
                        {
                            for (int t = 0; t < len; t++)
                            {
                                int p = idx(start + t);

                                if (!IsValid(res[p]))
                                    res[p] = a + (b - a) * (t + 1) / (len + 1);
                            }
                        }
                    }
                }
            }

            // Заполнение разрывов в строках и столбцах
            for (int i = 0; i < Height; i++)
            {
                int row = i;
                Bridge(Width, j => row * Width + j);
            }

            for (int j = 0; j < Width; j++)
            {
                int col = j;
                Bridge(Height, i => i * Width + col);
            }

            // Заполнение небольших замкнутых областей
            FillEnclosed(res, 3000);

            return new DepthMap
            {
                Height = Height,
                Width = Width,
                Data = res
            };
        }

        private void FillEnclosed(double[] a, int maxArea)
        {
            int n = Height * Width;

            var visited = new bool[n];
            var queue = new Queue<int>();

            int[] di = { -1, 1, 0, 0 };
            int[] dj = { 0, 0, -1, 1 };

            for (int s = 0; s < n; s++)
            {
                if (visited[s] || IsValid(a[s]))
                    continue;

                var cells = new List<int>();
                bool touchesBorder = false;

                visited[s] = true;
                queue.Enqueue(s);

                // Поиск связной области нулевых пикселей
                while (queue.Count > 0)
                {
                    int q = queue.Dequeue();
                    cells.Add(q);

                    int i = q / Width;
                    int j = q % Width;

                    if (i == 0 || j == 0 ||
                        i == Height - 1 || j == Width - 1)
                        touchesBorder = true;

                    for (int k = 0; k < 4; k++)
                    {
                        int ni = i + di[k];
                        int nj = j + dj[k];

                        if (ni < 0 || nj < 0 ||
                            ni >= Height || nj >= Width)
                            continue;

                        int nb = ni * Width + nj;

                        if (visited[nb] || IsValid(a[nb]))
                            continue;

                        visited[nb] = true;
                        queue.Enqueue(nb);
                    }
                }

                // Не заполняем большие области и области на границе
                if (touchesBorder || cells.Count > maxArea)
                    continue;

                var remaining = new HashSet<int>(cells);

                // Послойное заполнение от краёв к центру
                while (remaining.Count > 0)
                {
                    var updates = new List<(int idx, double val)>();

                    foreach (int q in remaining)
                    {
                        int i = q / Width;
                        int j = q % Width;

                        double sum = 0;
                        int cnt = 0;

                        for (int k = 0; k < 4; k++)
                        {
                            int ni = i + di[k];
                            int nj = j + dj[k];

                            if (ni < 0 || nj < 0 ||
                                ni >= Height || nj >= Width)
                                continue;

                            double v = a[ni * Width + nj];

                            if (IsValid(v))
                            {
                                sum += v;
                                cnt++;
                            }
                        }

                        if (cnt > 0)
                            updates.Add((q, sum / cnt));
                    }

                    if (updates.Count == 0)
                        break;

                    foreach (var (idx, val) in updates)
                    {
                        a[idx] = val;
                        remaining.Remove(idx);
                    }
                }
            }

        }


        public DepthMap Smooth(int iterations = 2, double strength = 0.3)
        {
            double[] current = (double[])Data.Clone();

            for (int iteration = 0; iteration < iterations; iteration++)
            {
                double[] next = (double[])current.Clone();

                for (int y = 1; y < Height - 1; y++)
                {
                    for (int x = 1; x < Width - 1; x++)
                    {
                        int index = y * Width + x;

                        if (!IsValid(current[index]))
                            continue;

                        double sum = 0;
                        int count = 0;

                        for (int dy = -1; dy <= 1; dy++)
                        {
                            for (int dx = -1; dx <= 1; dx++)
                            {
                                if (dx == 0 && dy == 0)
                                    continue;

                                double value =
                                    current[(y + dy) * Width + x + dx];

                                if (IsValid(value))
                                {
                                    sum += value;
                                    count++;
                                }
                            }
                        }

                        if (count > 0)
                        {
                            double average = sum / count;

                            next[index] =
                                current[index] * (1 - strength)
                                + average * strength;
                        }
                    }
                }

                current = next;
            }

            return new DepthMap
            {
                Height = Height,
                Width = Width,
                Data = current
            };
        }


    }
    internal static class Program
    {
        [STAThread]
        static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
        }
    }

    public class AppConfig
    {
        public InputConfig input { get; set; } = new();
        public OutputConfig output { get; set; } = new();
        public string reflection_model { get; set; } = "Phong";
        public LightConfig light { get; set; } = new();
        public CameraConfig camera { get; set; } = new();
    }

    public class InputConfig
    {
        public string file_name { get; set; } = "DepthMap_5.dat";
    }

    public class OutputConfig
    {
        public string file_name { get; set; } = "result";
        public string format { get; set; } = "OBJ";
    }

    public class LightConfig
    {
        public double lx { get; set; } = 0.3;
        public double ly { get; set; } = 0.4;
        public double lz { get; set; } = 0.85;
    }

    public class CameraConfig
    {
        public float rotation_x { get; set; } = 0.35f;
        public float rotation_y { get; set; } = 0.0f;
        public float zoom { get; set; } = 1.0f;
    }


    public struct Vertex3D
    {
        public double X;
        public double Y;
        public double Z;

        public Vertex3D(double x, double y, double z)
        {
            X = x;
            Y = y;
            Z = z;
        }
    }

    public struct Triangle3D
    {
        public int A;
        public int B;
        public int C;

        public Vertex3D Normal;

        public Triangle3D(int a, int b, int c)
        {
            A = a;
            B = b;
            C = c;
            Normal = new Vertex3D(0, 0, 0);
        }
    }

    public class MeshData
    {
        public List<Vertex3D> Vertices = new();
        public List<Triangle3D> Triangles = new();

        public static MeshData Build(DepthMap map)
        {
            MeshData mesh = new MeshData();

            int[,] indices = new int[map.Height, map.Width];

            // Изначально все индексы отсутствуют
            for (int y = 0; y < map.Height; y++)
            {
                for (int x = 0; x < map.Width; x++)
                {
                    indices[y, x] = -1;
                }
            }

            // Создаём вершины по карте глубины
            for (int y = 0; y < map.Height; y++)
            {
                for (int x = 0; x < map.Width; x++)
                {
                    double depth = map.Data[y * map.Width + x];

                    if (!DepthMap.IsValid(depth))
                        continue;

                    indices[y, x] = mesh.Vertices.Count;

                    mesh.Vertices.Add(
                        new Vertex3D(x, y, depth)
                    );
                }
            }

            // Создаём треугольники между соседними точками
            for (int y = 0; y < map.Height - 1; y++)
            {
                for (int x = 0; x < map.Width - 1; x++)
                {
                    int a = indices[y, x];
                    int b = indices[y, x + 1];
                    int c = indices[y + 1, x + 1];
                    int d = indices[y + 1, x];

                    // Первый треугольник
                    if (a >= 0 && b >= 0 && c >= 0)
                    {
                        mesh.Triangles.Add(
                            new Triangle3D(a, b, c)
                        );
                    }

                    // Второй треугольник
                    if (a >= 0 && c >= 0 && d >= 0)
                    {
                        mesh.Triangles.Add(
                            new Triangle3D(a, c, d)
                        );
                    }
                }
            }

            // Вычисляем нормали треугольников
            for (int i = 0; i < mesh.Triangles.Count; i++)
            {
                Triangle3D t = mesh.Triangles[i];

                Vertex3D p1 = mesh.Vertices[t.A];
                Vertex3D p2 = mesh.Vertices[t.B];
                Vertex3D p3 = mesh.Vertices[t.C];

                double ux = p2.X - p1.X;
                double uy = p2.Y - p1.Y;
                double uz = p2.Z - p1.Z;

                double vx = p3.X - p1.X;
                double vy = p3.Y - p1.Y;
                double vz = p3.Z - p1.Z;

                double nx = uy * vz - uz * vy;
                double ny = uz * vx - ux * vz;
                double nz = ux * vy - uy * vx;

                double length = Math.Sqrt(
                    nx * nx + ny * ny + nz * nz
                );

                if (length > 0.000001)
                {
                    nx /= length;
                    ny /= length;
                    nz /= length;
                }

                t.Normal = new Vertex3D(nx, ny, nz);

                mesh.Triangles[i] = t;
            }

            return mesh;
        }


        public void ExportOBJ(string path)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            using StreamWriter writer = new StreamWriter(path);

            foreach (var v in Vertices)
                writer.WriteLine(
                    FormattableString.Invariant($"v {v.X} {v.Y} {v.Z}")
                );

            foreach (var t in Triangles)
                writer.WriteLine($"f {t.A + 1} {t.B + 1} {t.C + 1}");
        }

        public void ExportSTL(string path)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            using StreamWriter writer = new StreamWriter(path);

            writer.WriteLine("solid depthmap");

            foreach (var t in Triangles)
            {
                writer.WriteLine( FormattableString.Invariant(  $"  facet normal {t.Normal.X} {t.Normal.Y} {t.Normal.Z}" ));
                writer.WriteLine("    outer loop");

                Vertex3D a = Vertices[t.A];
                Vertex3D b = Vertices[t.B];
                Vertex3D c = Vertices[t.C];

                writer.WriteLine(FormattableString.Invariant($"      vertex {a.X} {a.Y} {a.Z}"));
                writer.WriteLine(FormattableString.Invariant($"      vertex {b.X} {b.Y} {b.Z}"));
                writer.WriteLine(FormattableString.Invariant($"      vertex {c.X} {c.Y} {c.Z}"));

                writer.WriteLine("    endloop");
                writer.WriteLine("  endfacet");
            }

            writer.WriteLine("endsolid depthmap");
        }

        public void ExportPLY(string path)
        {
            CultureInfo inv = CultureInfo.InvariantCulture;
            using StreamWriter writer = new StreamWriter(path);

            writer.WriteLine("ply");
            writer.WriteLine("format ascii 1.0");
            writer.WriteLine($"element vertex {Vertices.Count}");
            writer.WriteLine("property double x");
            writer.WriteLine("property double y");
            writer.WriteLine("property double z");
            writer.WriteLine($"element face {Triangles.Count}");
            writer.WriteLine("property list uchar int vertex_indices");
            writer.WriteLine("end_header");

            foreach (var v in Vertices)
                writer.WriteLine(
                    FormattableString.Invariant($"{v.X} {v.Y} {v.Z}")
                );

            foreach (var t in Triangles)
                writer.WriteLine($"3 {t.A} {t.B} {t.C}");
        }

    }


    public class MainForm : Form
    {
        private readonly Panel canvas;
        private float rotationX = 0.35f;
        private float rotationY = 0.0f;
        private float zoom = 1.0f;
        private ComboBox modelSelector;
        private string reflectionModel = "Phong";

        private bool isDragging = false;
        private Point lastMousePosition;

        private DepthMap? depthMap;
        private MeshData? meshData;
        private string mapInfo = "Карта глубины не загружена";
        private AppConfig config = new AppConfig();

        public MainForm()
        {
            Text = "ЛР_4 ";
            Width = 1100;
            Height = 750;
            StartPosition = FormStartPosition.CenterScreen;
            MinimumSize = new Size(800, 600);


            // Верхняя панель управления
            Panel topPanel = new Panel
            {
                Dock = DockStyle.Top,
                Height = 65,
                BackColor = Color.FromArgb(45, 45, 50)
            };


            // Список моделей отражения
            modelSelector = new ComboBox
            {
                DropDownStyle = ComboBoxStyle.DropDownList,
                Width = 200,
                Height = 30,
                Font = new Font("Arial", 11),
                Location = new Point(20, 17),
                BackColor = Color.FromArgb(55, 55, 60),
                ForeColor = Color.White,
                Visible = true
            };

            modelSelector.Items.Add("Lambert");
            modelSelector.Items.Add("Phong");
            modelSelector.Items.Add("Torrance-Sparrow");

            modelSelector.SelectedItem = reflectionModel;

            modelSelector.SelectedIndexChanged += (sender, e) =>
            {
                reflectionModel = modelSelector.SelectedItem?.ToString() ?? "Phong";
                canvas.Invalidate();
            };

            topPanel.Controls.Add(modelSelector);


            Button objButton = new Button
            {
                Text = "Экспорт OBJ",
                Location = new Point(250, 15),
                Size = new Size(130, 35),
                BackColor = Color.FromArgb(65, 65, 75),
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat
            };

            Button stlButton = new Button
            {
                Text = "Экспорт STL",
                Location = new Point(390, 15),
                Size = new Size(130, 35),
                BackColor = Color.FromArgb(65, 65, 75),
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat
            };

            Button plyButton = new Button
            {
                Text = "Экспорт PLY",
                Location = new Point(530, 15),
                Size = new Size(130, 35),
                BackColor = Color.FromArgb(65, 65, 75),
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat
            };

            objButton.Click += (sender, e) => ExportMesh("OBJ");
            stlButton.Click += (sender, e) => ExportMesh("STL");
            plyButton.Click += (sender, e) => ExportMesh("PLY");

            topPanel.Controls.Add(objButton);
            topPanel.Controls.Add(stlButton);
            topPanel.Controls.Add(plyButton);


            // Область отображения 3D-модели
            canvas = new Panel
            {
                Dock = DockStyle.Fill,
                BackColor = Color.FromArgb(30, 30, 35)
            };

            canvas.Paint += Canvas_Paint;
            canvas.MouseDown += Canvas_MouseDown;
            canvas.MouseMove += Canvas_MouseMove;
            canvas.MouseUp += Canvas_MouseUp;
            canvas.MouseWheel += Canvas_MouseWheel;

            Controls.Add(canvas);
            Controls.Add(topPanel);
            topPanel.BringToFront();
            modelSelector.BringToFront();

            try
            {
                // Загружаем настройки из JSON
                string configPath = Path.Combine(
                    AppContext.BaseDirectory,
                    "config.json"
                );

                string json = File.ReadAllText(configPath);

                config = JsonSerializer.Deserialize<AppConfig>(
                    json,
                    new JsonSerializerOptions
                    {
                        PropertyNameCaseInsensitive = true
                    }
                ) ?? new AppConfig();

                // Применяем выбранную модель отражения
                reflectionModel = config.reflection_model;

                modelSelector.SelectedItem = reflectionModel;

                // Применяем положение камеры
                rotationX = config.camera.rotation_x;
                rotationY = config.camera.rotation_y;
                zoom = config.camera.zoom;


                // Загружаем карту глубины
                string path = Path.Combine(
                    AppContext.BaseDirectory,
                    config.input.file_name
                );

                DepthMap dm = DepthMap.Load(path).FillHoles();
                depthMap = dm;

                // Строим полигональную оболочку
                meshData = MeshData.Build(depthMap);

                mapInfo = $"Карта загружена: {dm.Height} × {dm.Width}";
                var depthRange = depthMap.Range();

                int validPoints = 0;
                int zeroPoints = 0;
                int otherInvalidPoints = 0;

                foreach (double d in depthMap.Data)
                {
                    if (DepthMap.IsValid(d))
                        validPoints++;
                    else if (d == 0)
                        zeroPoints++;
                    else
                        otherInvalidPoints++;
                }

                int invalidPoints = depthMap.Data.Length - validPoints;

                MessageBox.Show(
                    $"Проверка карты глубины и оболочки\n\n" +
                    $"Размер карты: {depthMap.Height} × {depthMap.Width}\n" +
                    $"Всего значений: {depthMap.Data.Length}\n" +
                    $"Корректных точек: {validPoints}\n" +
                    $"Нулевых значений: {zeroPoints}\n" +
                    $"Других некорректных значений: {otherInvalidPoints}\n" +
                    $"Минимальная глубина: {depthRange.min:F3}\n" +
                    $"Максимальная глубина: {depthRange.max:F3}\n\n" +
                    $"Вершин оболочки: {meshData.Vertices.Count}\n" +
                    $"Треугольников: {meshData.Triangles.Count}",
                    "Проверка оболочки"
                );
            }
            catch (Exception ex)
            {
                mapInfo = "Ошибка загрузки: " + ex.Message;

                MessageBox.Show(
                    ex.Message,
                    "Ошибка конфигурации или загрузки карты",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Error
                );
            }
        }


        private void ExportMesh(string format)
        {
            if (meshData == null)
            {
                MessageBox.Show("Полигональная оболочка не построена.");
                return;
            }

            string fileName = config.output.file_name;

            if (string.IsNullOrWhiteSpace(fileName))
                fileName = "result";

            string path = Path.Combine(
                AppContext.BaseDirectory,
                fileName + "." + format.ToLower()
            );

            try
            {
                if (format == "OBJ")
                    meshData.ExportOBJ(path);
                else if (format == "STL")
                    meshData.ExportSTL(path);
                else if (format == "PLY")
                    meshData.ExportPLY(path);

                MessageBox.Show(
                    $"Экспорт завершён!\n\n" +
                    $"Формат: {format}\n" +
                    $"Вершин: {meshData.Vertices.Count}\n" +
                    $"Треугольников: {meshData.Triangles.Count}\n\n" +
                    $"Файл сохранён:\n{path}",
                    "Экспорт оболочки"
                );
            }
            catch (Exception ex)
            {
                MessageBox.Show(
                    ex.Message,
                    "Ошибка экспорта",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Error
                );
            }
        }


        private void Canvas_Paint(object? sender, PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.Clear(Color.FromArgb(30, 30, 35));

            if (depthMap == null)
                return;

            int h = depthMap.Height;
            int w = depthMap.Width;

            double min = double.MaxValue;
            double max = double.MinValue;

            foreach (double d in depthMap.Data)
            {
                if (DepthMap.IsValid(d))
                {
                    min = Math.Min(min, d);
                    max = Math.Max(max, d);
                }
            }

            if (min > max)
                return;

            double range = Math.Max(max - min, 0.000001);
            int step = 1;

            int minX = w, maxX = 0;
            int minY = h, maxY = 0;

            for (int y = 0; y < h; y++)
            {
                for (int x = 0; x < w; x++)
                {
                    if (DepthMap.IsValid(depthMap.Data[y * w + x]))
                    {
                        minX = Math.Min(minX, x);
                        maxX = Math.Max(maxX, x);
                        minY = Math.Min(minY, y);
                        maxY = Math.Max(maxY, y);
                    }
                }
            }

            double centerX = (minX + maxX) / 2.0;
            double centerY = (minY + maxY) / 2.0;

            double sizeX = maxX - minX;
            double sizeY = maxY - minY;

            double radius = Math.Sqrt(
                sizeX * sizeX / 4.0 +
                sizeY * sizeY / 4.0 +
                2500
            );

            double scale = Math.Min(
                (canvas.Width - 100.0) / (2 * radius),
                (canvas.Height - 120.0) / (2 * radius)
            );

            double GetZ(int x, int y)
            {
                return (depthMap.Data[y * w + x] - min) / range * 100 - 50;
            }

            // Вычисление нормали в каждой точке поверхности
            (double x, double y, double z) GetNormal(int x, int y)
            {
                double dzdx = 0;
                double dzdy = 0;

                bool left = x > 0 &&
                    DepthMap.IsValid(depthMap.Data[y * w + x - 1]);

                bool right = x < w - 1 &&
                    DepthMap.IsValid(depthMap.Data[y * w + x + 1]);

                bool up = y > 0 &&
                    DepthMap.IsValid(depthMap.Data[(y - 1) * w + x]);

                bool down = y < h - 1 &&
                    DepthMap.IsValid(depthMap.Data[(y + 1) * w + x]);

                if (left && right)
                    dzdx = (GetZ(x + 1, y) - GetZ(x - 1, y)) / 2.0;
                else if (right)
                    dzdx = GetZ(x + 1, y) - GetZ(x, y);
                else if (left)
                    dzdx = GetZ(x, y) - GetZ(x - 1, y);

                if (up && down)
                    dzdy = (GetZ(x, y + 1) - GetZ(x, y - 1)) / 2.0;
                else if (down)
                    dzdy = GetZ(x, y + 1) - GetZ(x, y);
                else if (up)
                    dzdy = GetZ(x, y) - GetZ(x, y - 1);

                // Векторное произведение касательных поверхности
                double nx = -dzdy;
                double ny = dzdx;
                double nz = 1.0;

                double length = Math.Sqrt(nx * nx + ny * ny + nz * nz);

                return (nx / length, ny / length, nz / length);
            }

            // Заранее вычисляем нормали для всех точек
            var normals =
                new (double x, double y, double z)[h, w];

            for (int y = 0; y < h; y++)
            {
                for (int x = 0; x < w; x++)
                {
                    if (DepthMap.IsValid(depthMap.Data[y * w + x]))
                        normals[y, x] = GetNormal(x, y);
                }
            }

            // Проекция точки на экран
            PointF Project(int x, int y, double d)
            {
                double px = x - centerX;
                double py = centerY - y;
                double pz = (d - min) / range * 100 - 50;

                double cosX = Math.Cos(rotationX);
                double sinX = Math.Sin(rotationX);

                double rotatedY = py * cosX - pz * sinX;

                double cosY = Math.Cos(rotationY);
                double sinY = Math.Sin(rotationY);

                double rotatedX = px * cosY + pz * sinY;

                float screenX = (float)(
                    canvas.Width / 2.0 + rotatedX * scale * zoom
                );

                float screenY = (float)(
                    canvas.Height / 2.0 - rotatedY * scale * zoom
                );

                return new PointF(screenX, screenY);
            }

           
            // Направление источника света из config.json
            double lx = config.light.lx;
            double ly = config.light.ly;
            double lz = config.light.lz;

            // Нормализация направления света
            double lightLength = Math.Sqrt(
                lx * lx + ly * ly + lz * lz
            );

            if (lightLength > 0.0001)
            {
                lx /= lightLength;
                ly /= lightLength;
                lz /= lightLength;
            }

            // Поворот нормали вместе с поверхностью
            (double x, double y, double z) RotateNormal(
                double nx, double ny, double nz)
            {
                double cosX = Math.Cos(rotationX);
                double sinX = Math.Sin(rotationX);

                double ry = ny * cosX - nz * sinX;
                double rz = ny * sinX + nz * cosX;

                double cosY = Math.Cos(rotationY);
                double sinY = Math.Sin(rotationY);

                double rx = nx * cosY + rz * sinY;
                double finalZ = -nx * sinY + rz * cosY;

                return (rx, ry, finalZ);
            }

            // Палитра цветов с разной яркостью освещения
            const int depthLevels = 32;
            const int lightLevels = 64;

            Brush[,] brushes = new Brush[depthLevels, lightLevels];

            for (int i = 0; i < depthLevels; i++)
            {
                int r = 30 + i * 6;
                int green = 90 + i * 4;
                int b = 180 - i * 4;

                Color baseColor = Color.FromArgb(
                    Math.Min(r, 220),
                    Math.Min(green, 220),
                    Math.Max(b, 40)
                );

                for (int j = 0; j < lightLevels; j++)
                {
                    double intensity = 0.25 + 0.75 * j /
                        (double)(lightLevels - 1);

                    Color shadedColor = Color.FromArgb(
                        (int)(baseColor.R * intensity),
                        (int)(baseColor.G * intensity),
                        (int)(baseColor.B * intensity)
                    );

                    brushes[i, j] = new SolidBrush(shadedColor);
                }
            }

            // Построение и освещение треугольников
            for (int y = 0; y < h - step; y += step)
            {
                for (int x = 0; x < w - step; x += step)
                {
                    double d1 = depthMap.Data[y * w + x];
                    double d2 = depthMap.Data[y * w + x + step];
                    double d3 = depthMap.Data[(y + step) * w + x];
                    double d4 = depthMap.Data[(y + step) * w + x + step];

                    if (!DepthMap.IsValid(d1) ||
                        !DepthMap.IsValid(d2) ||
                        !DepthMap.IsValid(d3) ||
                        !DepthMap.IsValid(d4))
                        continue;

                    PointF p1 = Project(x, y, d1);
                    PointF p2 = Project(x + step, y, d2);
                    PointF p3 = Project(x, y + step, d3);
                    PointF p4 = Project(x + step, y + step, d4);

                    // Средняя глубина ячейки
                    double average = (d1 + d2 + d3 + d4) / 4.0;

                    int colorIndex = (int)(
                        (average - min) / range * 31
                    );

                    colorIndex = Math.Clamp(colorIndex, 0, 31);

                    // Средняя нормаль четырёх вершин
                    var n1 = normals[y, x];
                    var n2 = normals[y, x + step];
                    var n3 = normals[y + step, x];
                    var n4 = normals[y + step, x + step];

                    double nx = (n1.x + n2.x + n3.x + n4.x) / 4.0;
                    double ny = (n1.y + n2.y + n3.y + n4.y) / 4.0;
                    double nz = (n1.z + n2.z + n3.z + n4.z) / 4.0;

                    var rotated = RotateNormal(nx, ny, nz);

                    double normalLength = Math.Sqrt(
                        rotated.x * rotated.x +
                        rotated.y * rotated.y +
                        rotated.z * rotated.z
                    );

                    if (normalLength > 0)
                    {
                        nx = rotated.x / normalLength;
                        ny = rotated.y / normalLength;
                        nz = rotated.z / normalLength;
                    }



                    double diffuse = Math.Max(
                        0,
                        nx * lx + ny * ly + nz * lz
                    );

                    double intensity;

                    if (reflectionModel == "Lambert")
                    {
                        // Модель Ламберта
                        intensity = 0.25 + 0.75 * diffuse;
                    }
                    else if (reflectionModel == "Phong")
                    {
                        // Модель Фонга
                        double rx = 2 * diffuse * nx - lx;
                        double ry = 2 * diffuse * ny - ly;
                        double rz = 2 * diffuse * nz - lz;

                        double viewX = 0;
                        double viewY = 0;
                        double viewZ = 1;

                        double specularDot = Math.Max(
                            0,
                            rx * viewX + ry * viewY + rz * viewZ
                        );

                        double shininess = 24;
                        double specular = Math.Pow(specularDot, shininess);

                        intensity = 0.20 + 0.55 * diffuse + 0.25 * specular;
                    }

                    else
                    {
                        // Модель Торренса — Сперроу (Кука — Торренса)

                        double viewX = 0;
                        double viewY = 0;
                        double viewZ = 1;

                        double ndotl = diffuse;
                        double ndotv = Math.Max(0, nx * viewX + ny * viewY + nz * viewZ);

                        double hx = lx + viewX;
                        double hy = ly + viewY;
                        double hz = lz + viewZ;

                        double hLength = Math.Sqrt(hx * hx + hy * hy + hz * hz);

                        if (hLength > 0.0001)
                        {
                            hx /= hLength;
                            hy /= hLength;
                            hz /= hLength;
                        }

                        double ndoth = Math.Max(0, nx * hx + ny * hy + nz * hz);
                        double vdoth = Math.Max(0, viewX * hx + viewY * hy + viewZ * hz);

                        double roughness = 0.35;
                        double alpha = roughness * roughness;
                        double alpha2 = alpha * alpha;

                        // Распределение микрограней GGX
                        double denominator = ndoth * ndoth * (alpha2 - 1) + 1;
                        double D = alpha2 / (Math.PI * denominator * denominator);

                        // Геометрический коэффициент Smith
                        double k = Math.Pow(roughness + 1, 2) / 8;

                        double Gv = ndotv / (ndotv * (1 - k) + k);
                        double Gl = ndotl / (ndotl * (1 - k) + k);
                        double G = Gv * Gl;

                        // Приближение Френеля Шлика
                        double f0 = 0.04;
                        double F = f0 + (1 - f0) * Math.Pow(1 - vdoth, 5);

                        double specular = 0;

                        if (ndotl > 0 && ndotv > 0)
                        {
                            specular = D * G * F / (4 * ndotl * ndotv + 0.0001);
                        }

                        intensity = 0.20 + 0.55 * ndotl + 0.25 * specular * ndotl;
                    }


                    intensity = Math.Clamp(intensity, 0.0, 1.0);




                    int lightIndex = (int)(
                        intensity * (lightLevels - 1)
                    );

                    lightIndex = Math.Clamp(
                        lightIndex, 0, lightLevels - 1
                    );

                    g.FillPolygon(
                        brushes[colorIndex, lightIndex],
                        new PointF[] { p1, p3, p2 }
                    );

                    g.FillPolygon(
                        brushes[colorIndex, lightIndex],
                        new PointF[] { p2, p3, p4 }
                    );
                }
            }

            // Освобождение ресурсов кистей
            for (int i = 0; i < depthLevels; i++)
            {
                for (int j = 0; j < lightLevels; j++)
                    brushes[i, j].Dispose();
            }

            using Font font = new Font("Segoe UI", 10);
            using Brush textBrush = new SolidBrush(Color.LightGreen);

            g.DrawString(
                $"Карта глубины: {h} × {w}",
                font,
                textBrush,
                15,
                15
            );
        }



        private void Canvas_MouseDown(object? sender, MouseEventArgs e)
        {
            if (e.Button == MouseButtons.Left)
            {
                isDragging = true;
                lastMousePosition = e.Location;
            }
        }

        private void Canvas_MouseMove(object? sender, MouseEventArgs e)
        {
            if (!isDragging)
                return;

            int dx = e.X - lastMousePosition.X;
            int dy = e.Y - lastMousePosition.Y;

            rotationY += dx * 0.01f;
            rotationX += dy * 0.01f;

            lastMousePosition = e.Location;
            canvas.Invalidate();
        }

        private void Canvas_MouseUp(object? sender, MouseEventArgs e)
        {
            if (e.Button == MouseButtons.Left)
                isDragging = false;
        }

        private void Canvas_MouseWheel(object? sender, MouseEventArgs e)
        {
            zoom *= e.Delta > 0 ? 1.1f : 0.9f;
            zoom = Math.Clamp(zoom, 0.2f, 5.0f);

            canvas.Invalidate();
        }


    }
}
