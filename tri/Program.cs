// Управление в окне визуализации:
//   ЛКМ + движение - вращение модели
//   Колесо мыши    - масштабирование камеры (приближение/отдаление)
//   Вверх/Вниз     - масштабирование оси глубины (Z)
//   Вправо/Влево   - изменение порога отсечения разрывов глубины (jump)
//   H              - включение/выключение закрытия мелких дыр
//   W              - переключение режима каркаса / заливки
//   E              - экспорт текущей модели в файл .obj
//   I              - инверсия нормалей (переворот модели)
//   Esc            - выход из программы

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using OpenTK.Graphics.OpenGL;
using OpenTK.Mathematics;
using OpenTK.Windowing.Common;
using OpenTK.Windowing.Desktop;
using Keys = OpenTK.Windowing.GraphicsLibraryFramework.Keys;
using MouseButton = OpenTK.Windowing.GraphicsLibraryFramework.MouseButton;

// 1. ЧТЕНИЕ И ПРЕДОБРАБОТКА КАРТЫ ГЛУБИНЫ
class DepthMap
{
    public int Height, Width;
    public double[] Data = Array.Empty<double>();

    // Индексатор для доступа к глубине по 2D-координатам (i - строка, j - столбец)
    public double this[int i, int j] => Data[i * Width + j];

    // Функция проверки валидности значения глубины (исключает нули, NaN и бесконечности)
    public static bool IsValid(double d) => d != 0 && !double.IsNaN(d) && !double.IsInfinity(d);

    // Метод считывает бинарный файл, определяет тип заголовка и заполняет массив данных
    public static DepthMap Load(string path)
    {
        byte[] b = File.ReadAllBytes(path);
        long len = b.Length;
        int h = 0, w = 0, headerSize = 0;

        // Локальная функция для проверки гипотезы о размере заголовка (8 или 16 байт)
        bool Try(long hh, long ww, int hs)
        {
            if (hh <= 0 || ww <= 0 || hh > 100000 || ww > 100000) return false;
            if (hs + 8L * hh * ww != len) return false; // Проверка соответствия размера файла
            h = (int)hh; w = (int)ww; headerSize = hs;
            return true;
        }

        // Перебор вариантов чтения заголовка: Int32, Int64 или Double
        bool ok = len >= 8 && Try(BitConverter.ToInt32(b, 0), BitConverter.ToInt32(b, 4), 8)
               || len >= 16 && Try(BitConverter.ToInt64(b, 0), BitConverter.ToInt64(b, 8), 16)
               || len >= 16 && Try((long)BitConverter.ToDouble(b, 0), (long)BitConverter.ToDouble(b, 8), 16);
        if (!ok) throw new InvalidDataException("Не удалось определить формат заголовка файла.");

        var dm = new DepthMap { Height = h, Width = w, Data = new double[h * w] };
        // Быстрое копирование бинарных данных в массив double
        System.Buffer.BlockCopy(b, headerSize, dm.Data, 0, 8 * h * w);
        return dm;
    }

    // Метод выполняет заполнение мелких дыр (нулевых пикселей) интерполяцией
    public DepthMap FillHoles(int maxGap = 10, double maxDiffFraction = 0.2)
    {
        var (mn, mx) = Range();
        double maxDiff = (mx - mn) * maxDiffFraction;
        var res = (double[])Data.Clone();

        // Локальная функция для заливки разрывов вдоль строк или столбцов
        void Bridge(int count, Func<int, int> idx)
        {
            int k = 0;
            while (k < count)
            {
                if (IsValid(Data[idx(k)])) { k++; continue; }
                int start = k;
                while (k < count && !IsValid(Data[idx(k)])) k++;
                int len = k - start;
                // Если разрыв мал и значения по краям близки - заполняем линейно
                if (start > 0 && k < count && len <= maxGap)
                {
                    double a = Data[idx(start - 1)], b = Data[idx(k)];
                    if (Math.Abs(a - b) <= maxDiff)
                        for (int t = 0; t < len; t++)
                        {
                            int p = idx(start + t);
                            if (!IsValid(res[p]))
                                res[p] = a + (b - a) * (t + 1) / (len + 1);
                        }
                }
            }
        }

        // Проход по всем строкам и столбцам
        for (int i = 0; i < Height; i++) { int row = i; Bridge(Width, j => row * Width + j); }
        for (int j = 0; j < Width; j++) { int col = j; Bridge(Height, i => i * Width + col); }

        // Заливка внутренних замкнутых пустот
        FillEnclosed(res, 3000);
        return new DepthMap { Height = Height, Width = Width, Data = res };
    }

    // Метод вычисляет минимальное и максимальное валидное значение глубины
    public (double min, double max) Range()
    {
        double mn = double.MaxValue, mx = double.MinValue;
        foreach (var d in Data)
            if (IsValid(d)) { if (d < mn) mn = d; if (d > mx) mx = d; }
        return mn > mx ? (0, 1) : (mn, mx);
    }

    // Метод заливки областей нулей, не касающихся границ изображения (BFS + послойное заполнение)
    void FillEnclosed(double[] a, int maxArea)
    {
        int n = Height * Width;
        var visited = new bool[n];
        var queue = new Queue<int>();
        int[] di = { -1, 1, 0, 0 };
        int[] dj = { 0, 0, -1, 1 };

        for (int s = 0; s < n; s++)
        {
            if (visited[s] || IsValid(a[s])) continue;

            var cells = new List<int>();
            bool touchesBorder = false;
            visited[s] = true;
            queue.Enqueue(s);

            // Поиск в ширину (BFS) для выделения области
            while (queue.Count > 0)
            {
                int q = queue.Dequeue();
                cells.Add(q);
                int i = q / Width, j = q % Width;
                if (i == 0 || j == 0 || i == Height - 1 || j == Width - 1) touchesBorder = true;
                for (int k = 0; k < 4; k++)
                {
                    int ni = i + di[k], nj = j + dj[k];
                    if (ni < 0 || nj < 0 || ni >= Height || nj >= Width) continue;
                    int nb = ni * Width + nj;
                    if (visited[nb] || IsValid(a[nb])) continue;
                    visited[nb] = true;
                    queue.Enqueue(nb);
                }
            }
            // Если область касается края или слишком велика - пропускаем
            if (touchesBorder || cells.Count > maxArea) continue;

            // Послойное заполнение от краёв к центру
            var remaining = new HashSet<int>(cells);
            while (remaining.Count > 0)
            {
                var updates = new List<(int idx, double val)>();
                foreach (int q in remaining)
                {
                    int i = q / Width, j = q % Width;
                    double sum = 0; int cnt = 0;
                    for (int k = 0; k < 4; k++)
                    {
                        int ni = i + di[k], nj = j + dj[k];
                        if (ni < 0 || nj < 0 || ni >= Height || nj >= Width) continue;
                        double v = a[ni * Width + nj];
                        if (IsValid(v)) { sum += v; cnt++; }
                    }
                    if (cnt > 0) updates.Add((q, sum / cnt));
                }
                if (updates.Count == 0) break;
                foreach (var (idx, val) in updates) { a[idx] = val; remaining.Remove(idx); }
            }
        }
    }
}


// 2. ПОСТРОЕНИЕ ТРЕХМЕРНОЙ ОБОЛОЧКИ И ТРИАНГУЛЯЦИЯ
class Mesh
{
    public List<Vector3> Vertices = new();
    public List<Vector3> Normals = new();
    public List<int[]> Faces = new();

    // Метод строит полигональную сетку на основе карты глубины
    // jumpFraction - доля от диапазона глубин, определяющая максимальный перепад (отсечение шума)
    public static Mesh Build(DepthMap dm, double zScale, double jumpFraction, bool invert = false)
    {
        var m = new Mesh();
        int H = dm.Height, W = dm.Width;
        var (mn, mx) = dm.Range();
        double maxJump = (mx - mn) * jumpFraction;

        var tris = new List<int[]>(); // Список треугольников (индексы пикселей)

        // Локальная функция добавления треугольника с проверкой на допустимый перепад
        void TryAdd(int a, int b, int c)
        {
            double da = dm.Data[a], db = dm.Data[b], dc = dm.Data[c];
            if (!DepthMap.IsValid(da) || !DepthMap.IsValid(db) || !DepthMap.IsValid(dc)) return;
            double hi = Math.Max(da, Math.Max(db, dc)), lo = Math.Min(da, Math.Min(db, dc));
            if (hi - lo > maxJump) return; // Отсекаем треугольники с огромным перепадом высот
            tris.Add(new[] { a, b, c });
        }

        // Проход по сетке 2x2 пикселя и создание двух треугольников на квадрат
        for (int i = 0; i < H - 1; i++)
            for (int j = 0; j < W - 1; j++)
            {
                int p00 = i * W + j, p01 = p00 + 1, p10 = p00 + W, p11 = p10 + 1;
                TryAdd(p00, p10, p01);
                TryAdd(p01, p10, p11);
            }

        // Создание вершин только для пикселей, вошедших в валидные треугольники
        var vid = new int[H * W];
        Array.Fill(vid, -1);
        foreach (var t in tris)
        {
            var f = new int[3];
            for (int k = 0; k < 3; k++)
            {
                int p = t[k];
                if (vid[p] < 0)
                {
                    vid[p] = m.Vertices.Count;
                    int i = p / W, j = p % W;
                    double d = dm.Data[p];
                    double z = invert ? d : -d;
                    // Ортогональная проекция: X и Y берутся из пиксельных координат, Z - из глубины
                    m.Vertices.Add(new Vector3(j, H - 1 - i, (float)(z * zScale)));
                }
                f[k] = vid[p];
            }
            if (invert) (f[1], f[2]) = (f[2], f[1]); // Инверсия обхода для сохранения нормалей
            m.Faces.Add(f);
        }

        m.ComputeNormals();
        return m;
    }

    // Метод сглаживания вершин (Лапласиан) для устранения шума сенсора
    public void SmoothVertices(int iterations = 1)
    {
        if (Vertices.Count == 0) return;

        // Построение списков смежности (соседей) для каждой вершины
        var neighbors = new List<int>[Vertices.Count];
        for (int i = 0; i < neighbors.Length; i++) neighbors[i] = new List<int>();

        foreach (var f in Faces)
        {
            neighbors[f[0]].Add(f[1]); neighbors[f[0]].Add(f[2]);
            neighbors[f[1]].Add(f[0]); neighbors[f[1]].Add(f[2]);
            neighbors[f[2]].Add(f[0]); neighbors[f[2]].Add(f[1]);
        }

        // Итеративное смещение вершин к среднему положению соседей
        for (int it = 0; it < iterations; it++)
        {
            var newVerts = new List<Vector3>(Vertices.Count);
            for (int i = 0; i < Vertices.Count; i++)
            {
                if (neighbors[i].Count == 0) { newVerts.Add(Vertices[i]); continue; }

                Vector3 avg = Vector3.Zero;
                foreach (int n in neighbors[i]) avg += Vertices[n];
                avg /= neighbors[i].Count;

                // Коэффициент 0.5 определяет силу сглаживания (сдвиг на половину пути к среднему)
                newVerts.Add(Vector3.Lerp(Vertices[i], avg, 0.5f));
            }
            Vertices = newVerts;
        }
        ComputeNormals(); // Пересчет нормалей после изменения геометрии
    }

    // Метод вычисления нормалей для каждой вершины (для корректного освещения)
    void ComputeNormals()
    {
        var n = new Vector3[Vertices.Count];
        foreach (var f in Faces)
        {
            // Векторное произведение ребер дает нормаль к грани
            Vector3 fn = Vector3.Cross(Vertices[f[1]] - Vertices[f[0]],
                                       Vertices[f[2]] - Vertices[f[0]]);
            foreach (int k in f) n[k] += fn;
        }
        Normals.Clear();
        foreach (var v in n)
            Normals.Add(v.LengthSquared > 0 ? v.Normalized() : Vector3.UnitZ);
    }


    // 3. ЭКСПОРТ В ФОРМАТ WAVEFRONT OBJ (ASCII)
    public void SaveObj(string path)
    {
        var ci = CultureInfo.InvariantCulture;
        using var sw = new StreamWriter(path, false, new UTF8Encoding(false));
        sw.WriteLine("# Wavefront OBJ, exported from depth map (LR3, variant 5)");
        sw.WriteLine($"# vertices: {Vertices.Count}, faces: {Faces.Count}");
        sw.WriteLine("o DepthMapSurface");

        // Запись координат вершин
        foreach (var v in Vertices)
            sw.WriteLine(string.Format(ci, "v {0:F6} {1:F6} {2:F6}", v.X, v.Y, v.Z));

        // Запись векторов нормалей
        foreach (var n in Normals)
            sw.WriteLine(string.Format(ci, "vn {0:F6} {1:F6} {2:F6}", n.X, n.Y, n.Z));

        sw.WriteLine("s 1");

        // Запись полигонов (индексы вершин и нормалей начинаются с 1)
        foreach (var f in Faces)
            sw.WriteLine($"f {f[0] + 1}//{f[0] + 1} {f[1] + 1}//{f[1] + 1} {f[2] + 1}//{f[2] + 1}");
    }
}

// 4. ВИЗУАЛИЗАЦИЯ С ИСПОЛЬЗОВАНИЕМ OPENGL (OpenTK)
class Viewer : GameWindow
{
    readonly DepthMap orig, filled;
    readonly string outPath;
    Mesh mesh = new();
    int list;
    float rotX = 0, rotY = 0, dist = 3f;
    bool wire = false, fill = true, invert = false;
    double zScale, jump = 1.0;
    Vector3 center = Vector3.Zero; float scale = 1f;

    public Viewer(DepthMap dm, string outPath, double zScale)
        : base(GameWindowSettings.Default,
               new NativeWindowSettings
               {
                   ClientSize = new Vector2i(900, 700),
                   Title = "Depth map viewer",
                   Profile = ContextProfile.Compatability
               })
    {
        orig = dm;
        filled = dm.FillHoles();
        this.outPath = outPath;

        // Автоматический подбор масштаба Z по размеру объекта
        var (dmin, dmax) = dm.Range();
        int minI = int.MaxValue, maxI = -1, minJ = int.MaxValue, maxJ = -1;
        for (int i = 0; i < dm.Height; i++)
            for (int j = 0; j < dm.Width; j++)
                if (DepthMap.IsValid(dm[i, j]))
                {
                    if (i < minI) minI = i; if (i > maxI) maxI = i;
                    if (j < minJ) minJ = j; if (j > maxJ) maxJ = j;
                }
        double objSize = Math.Max(maxI - minI + 1, maxJ - minJ + 1);
        this.zScale = zScale > 0 ? zScale : 0.15 * objSize / Math.Max(dmax - dmin, 1e-9);
    }

    // Метод перестроения модели и обновления списка отрисовки
    void Rebuild()
    {
        mesh = Mesh.Build(fill ? filled : orig, zScale, jump, invert);
        mesh.SmoothVertices(3); // Применение сглаживания для удаления артефактов

        // Центрирование модели в начале координат
        if (mesh.Vertices.Count > 0)
        {
            Vector3 min = new(float.MaxValue), max = new(float.MinValue);
            foreach (var v in mesh.Vertices) { min = Vector3.ComponentMin(min, v); max = Vector3.ComponentMax(max, v); }
            center = (min + max) / 2;
            Vector3 s = max - min;
            scale = 2f / Math.Max(s.X, Math.Max(s.Y, Math.Max(s.Z, 1e-6f)));
        }

        // Компиляция списка отрисовки OpenGL
        if (list != 0) GL.DeleteLists(list, 1);
        list = GL.GenLists(1);
        GL.NewList(list, ListMode.Compile);
        GL.Begin(PrimitiveType.Triangles);
        foreach (var f in mesh.Faces)
            foreach (int k in f)
            {
                var n = mesh.Normals[k]; var v = mesh.Vertices[k];
                GL.Normal3(n.X, n.Y, n.Z);
                GL.Vertex3(v.X, v.Y, v.Z);
            }
        GL.End();
        GL.EndList();

        // Обновление заголовка окна с текущими параметрами
        Title = $"Z-scale={zScale:F3}  порог={jump:F3}  дыры={(fill ? "закрыты" : "нет")}  " +
                $"треугольников={mesh.Faces.Count}";
    }

    protected override void OnLoad()
    {
        base.OnLoad();
        // Настройка базовых параметров освещения
        GL.ClearColor(0.12f, 0.12f, 0.15f, 1f);
        GL.Enable(EnableCap.DepthTest);
        GL.Enable(EnableCap.Lighting);
        GL.Enable(EnableCap.Light0);
        GL.Enable(EnableCap.ColorMaterial);
        GL.Enable(EnableCap.Normalize);
        GL.LightModel(LightModelParameter.LightModelTwoSide, 1);
        Rebuild();
    }

    protected override void OnResize(ResizeEventArgs e)
    {
        base.OnResize(e);
        GL.Viewport(0, 0, e.Width, e.Height);
    }

    // Обработка движения мыши для вращения модели
    protected override void OnMouseMove(MouseMoveEventArgs e)
    {
        base.OnMouseMove(e);
        if (MouseState.IsButtonDown(MouseButton.Left))
        {
            rotY += e.DeltaX * 0.4f;
            rotX += e.DeltaY * 0.4f;
        }
    }

    // Обработка колесика мыши для зума
    protected override void OnMouseWheel(MouseWheelEventArgs e)
    {
        base.OnMouseWheel(e);
        dist = Math.Clamp(dist - e.OffsetY * 0.2f, 0.5f, 20f);
    }

    // Обработка клавиатуры для управления параметрами
    protected override void OnKeyDown(KeyboardKeyEventArgs e)
    {
        base.OnKeyDown(e);
        switch (e.Key)
        {
            case Keys.Escape: Close(); break;
            case Keys.W: wire = !wire; break;
            case Keys.H: fill = !fill; Rebuild(); break;
            case Keys.Up: zScale *= 1.25; Rebuild(); break;
            case Keys.Down: zScale *= 0.8; Rebuild(); break;
            case Keys.Right: jump = Math.Min(1.0, jump * 1.5); Rebuild(); break;
            case Keys.Left: jump = Math.Max(0.001, jump / 1.5); Rebuild(); break;
            case Keys.I: invert = !invert; Rebuild(); break;
            case Keys.E:
                mesh.SaveObj(outPath);
                Console.WriteLine($"Сохранено: {Path.GetFullPath(outPath)}");
                Title += "  [сохранено]";
                break;
        }
    }

    // Основной цикл отрисовки кадра
    protected override void OnRenderFrame(FrameEventArgs args)
    {
        base.OnRenderFrame(args);
        GL.Clear(ClearBufferMask.ColorBufferBit | ClearBufferMask.DepthBufferBit);

        // Настройка матрицы проекции
        GL.MatrixMode(MatrixMode.Projection);
        var p = Matrix4.CreatePerspectiveFieldOfView(MathHelper.DegreesToRadians(45f),
                    Size.X / (float)Math.Max(Size.Y, 1), 0.1f, 100f);
        GL.LoadMatrix(ref p);

        // Настройка матрицы вида (камера)
        GL.MatrixMode(MatrixMode.Modelview);
        GL.LoadIdentity();
        GL.Translate(0, 0, -dist);
        GL.Light(LightName.Light0, LightParameter.Position, new float[] { 0.5f, 1f, 1f, 0f });
        GL.Rotate(rotX, 1, 0, 0);
        GL.Rotate(rotY, 0, 1, 0);
        GL.Scale(scale, scale, scale);
        GL.Translate(-center.X, -center.Y, -center.Z);

        // Выбор режима отрисовки (каркас или заливка) и вызов скомпилированного списка
        GL.PolygonMode(MaterialFace.FrontAndBack, wire ? PolygonMode.Line : PolygonMode.Fill);
        GL.Color3(0.75f, 0.8f, 0.9f);
        GL.CallList(list);

        SwapBuffers();
    }
}

// ТОЧКА ВХОДА В ПРОГРАММУ
static class Program
{
    [STAThread]
    static void Main(string[] args)
    {
        try
        {
            string inPath;
            // Если путь не передан аргументом, открывается диалоговое окно выбора файла
            if (args.Length >= 1)
            {
                inPath = args[0];
            }
            else
            {
                using var dlg = new System.Windows.Forms.OpenFileDialog
                {
                    Title = "Выберите файл карты глубины",
                    Filter = "Карта глубины (*.dat)|*.dat|Все файлы (*.*)|*.*"
                };
                if (dlg.ShowDialog() != System.Windows.Forms.DialogResult.OK) return;
                inPath = dlg.FileName;
            }

            // Определение пути для выходного файла и масштаба (если передан)
            string outPath = args.Length > 1 ? args[1] : Path.ChangeExtension(inPath, ".obj");
            double zScale = args.Length > 2 ? double.Parse(args[2], CultureInfo.InvariantCulture) : 0.0;

            var dm = DepthMap.Load(inPath);
            var (mn, mx) = dm.Range();

            // Вывод информации о загруженной карте
            System.Windows.Forms.MessageBox.Show(
                $"Height={dm.Height}, Width={dm.Width}\n" +
                $"Диапазон глубины: {mn:F3} .. {mx:F3}\n" +
                $"Выходной файл (клавиша E):\n{outPath}\n\n" +
                "Нажмите OK, чтобы открыть окно просмотра.",
                "Карта глубины загружена");

            using var win = new Viewer(dm, outPath, zScale);
            win.Run();
        }
        catch (Exception ex)
        {
            System.Windows.Forms.MessageBox.Show(ex.ToString(), "Ошибка");
        }
    }
}