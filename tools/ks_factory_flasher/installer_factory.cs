using System;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.Compression;
using System.Reflection;
using System.Security.Cryptography;
using System.Threading;
using System.Windows.Forms;
using Microsoft.Win32;

[assembly: AssemblyTitle("凯上调试盒产线烧录工具 安装程序")]
[assembly: AssemblyProduct("KS Factory Flasher")]
[assembly: AssemblyCompany("KS Photonics")]
[assembly: AssemblyVersion("1.0.0.0")]

namespace KsStudioInstaller
{
    static class FactoryInstallerCore
    {
        public const string AppKey = "KS_Factory_Flasher";
        public const string AppName = "凯上调试盒产线烧录工具";
        public const string AppVersion = "1.0.0";
        public const string ExeName = "KS_Factory_Flasher.exe";
        public const string IconName = "ks_factory.ico";
        public const string ResourceName = "KS_FACTORY_PAYLOAD.zip";
        public const string SigResourceName = "KS_FACTORY_PAYLOAD.zip.sig";
        public const string UninstRegPath = @"Software\Microsoft\Windows\CurrentVersion\Uninstall\" + AppKey;

        public static string DefaultInstallDir
        {
            get
            {
                return Path.Combine(
                    Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                    AppKey);
            }
        }

        public static void StopRunningApp()
        {
            try
            {
                foreach (Process p in Process.GetProcessesByName("KS_Factory_Flasher"))
                {
                    try { p.Kill(); p.WaitForExit(3000); } catch { }
                }
            }
            catch { }
        }

        public static void CreateShortcut(string lnkPath, string targetPath, string workingDir, string iconPath, string desc)
        {
            Type shellType = Type.GetTypeFromProgID("WScript.Shell");
            if (shellType == null) throw new InvalidOperationException("无法创建快捷方式组件");
            object shell = Activator.CreateInstance(shellType);
            object shortcut = shellType.InvokeMember("CreateShortcut", BindingFlags.InvokeMethod, null, shell, new object[] { lnkPath });
            Type scType = shortcut.GetType();
            scType.InvokeMember("TargetPath", BindingFlags.SetProperty, null, shortcut, new object[] { targetPath });
            scType.InvokeMember("WorkingDirectory", BindingFlags.SetProperty, null, shortcut, new object[] { workingDir });
            scType.InvokeMember("Description", BindingFlags.SetProperty, null, shortcut, new object[] { desc });
            if (!string.IsNullOrEmpty(iconPath) && File.Exists(iconPath))
                scType.InvokeMember("IconLocation", BindingFlags.SetProperty, null, shortcut, new object[] { iconPath + ",0" });
            scType.InvokeMember("Save", BindingFlags.InvokeMethod, null, shortcut, null);
        }

        public static void Install(string installDir, bool makeDesktop, bool makeStartMenu, Action<int, string> progress)
        {
            if (string.IsNullOrWhiteSpace(installDir))
                throw new ArgumentException("安装路径不能为空");

            progress(5, "正在校验产线安装包签名...");
            Assembly asm = Assembly.GetExecutingAssembly();
            byte[] payloadBytes;
            byte[] sigBytes;
            using (Stream res = asm.GetManifestResourceStream(ResourceName))
            {
                if (res == null) throw new InvalidOperationException("安装包缺少主资源");
                using (MemoryStream ms = new MemoryStream()) { res.CopyTo(ms); payloadBytes = ms.ToArray(); }
            }
            using (Stream sres = asm.GetManifestResourceStream(SigResourceName))
            {
                if (sres == null) throw new InvalidOperationException("安装包缺少签名资源");
                using (MemoryStream ms = new MemoryStream()) { sres.CopyTo(ms); sigBytes = ms.ToArray(); }
            }
            if (sigBytes.Length != 64)
                throw new InvalidOperationException("安装包签名格式异常，已中止安装");

            using (CngKey pubKey = CngKey.Import(KsSignPubKey.CngPublicBlob, CngKeyBlobFormat.EccPublicBlob))
            using (ECDsaCng ecdsa = new ECDsaCng(pubKey))
            {
                ecdsa.HashAlgorithm = CngAlgorithm.Sha256;
                if (!ecdsa.VerifyData(payloadBytes, sigBytes))
                    throw new InvalidOperationException("安装包完整性校验失败，文件可能被篡改！");
            }

            progress(10, "正在停止旧版本进程...");
            StopRunningApp();
            Directory.CreateDirectory(installDir);

            using (MemoryStream res = new MemoryStream(payloadBytes))
            using (ZipArchive zip = new ZipArchive(res, ZipArchiveMode.Read))
            {
                int total = Math.Max(1, zip.Entries.Count);
                int idx = 0;
                foreach (ZipArchiveEntry entry in zip.Entries)
                {
                    idx++;
                    string rel = entry.FullName.Replace('/', Path.DirectorySeparatorChar);
                    string dst = Path.Combine(installDir, rel);
                    if (string.IsNullOrEmpty(entry.Name))
                    {
                        Directory.CreateDirectory(dst);
                        continue;
                    }
                    string parent = Path.GetDirectoryName(dst);
                    if (!string.IsNullOrEmpty(parent)) Directory.CreateDirectory(parent);
                    entry.ExtractToFile(dst, true);
                    int pct = 12 + (int)((idx * 70L) / total);
                    if ((idx % 12 == 0) || (idx == total))
                        progress(pct, "正在解压产线程序 (" + idx + "/" + total + ")...");
                }
            }

            progress(86, "正在写入卸载入口...");
            string selfExe = asm.Location;
            string uninstExe = Path.Combine(installDir, "Uninstall.exe");
            if (!string.Equals(Path.GetFullPath(selfExe), Path.GetFullPath(uninstExe), StringComparison.OrdinalIgnoreCase))
                File.Copy(selfExe, uninstExe, true);

            string targetExe = Path.Combine(installDir, ExeName);
            string iconPath = Path.Combine(installDir, IconName);

            if (makeDesktop)
            {
                string deskDir = Environment.GetFolderPath(Environment.SpecialFolder.DesktopDirectory);
                CreateShortcut(Path.Combine(deskDir, AppName + ".lnk"), targetExe, installDir, iconPath, AppName);
            }
            if (makeStartMenu)
            {
                string smDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.Programs), AppName);
                Directory.CreateDirectory(smDir);
                CreateShortcut(Path.Combine(smDir, AppName + ".lnk"), targetExe, installDir, iconPath, AppName);
                CreateShortcut(Path.Combine(smDir, "卸载" + AppName + ".lnk"), uninstExe, installDir, iconPath, "卸载" + AppName);
                using (RegistryKey rk = Registry.CurrentUser.CreateSubKey(UninstRegPath))
                    rk.SetValue("StartMenuDir", smDir);
            }
            using (RegistryKey rk = Registry.CurrentUser.CreateSubKey(UninstRegPath))
            {
                rk.SetValue("DisplayName", AppName);
                rk.SetValue("DisplayVersion", AppVersion);
                rk.SetValue("Publisher", "KS Photonics");
                rk.SetValue("InstallLocation", installDir);
                rk.SetValue("DisplayIcon", File.Exists(iconPath) ? iconPath : targetExe);
                rk.SetValue("UninstallString", "\"" + uninstExe + "\" --uninstall");
                rk.SetValue("NoModify", 1, RegistryValueKind.DWord);
                rk.SetValue("NoRepair", 1, RegistryValueKind.DWord);
            }
            progress(100, "安装完成！");
        }

        public static void Uninstall(bool silent)
        {
            StopRunningApp();
            string installDir = DefaultInstallDir;
            string smDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.Programs), AppName);
            try
            {
                using (RegistryKey rk = Registry.CurrentUser.OpenSubKey(UninstRegPath))
                {
                    if (rk != null)
                    {
                        installDir = (rk.GetValue("InstallLocation") as string) ?? installDir;
                        smDir = (rk.GetValue("StartMenuDir") as string) ?? smDir;
                    }
                }
            }
            catch { }
            try { string d = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.DesktopDirectory), AppName + ".lnk"); if (File.Exists(d)) File.Delete(d); } catch { }
            try { if (Directory.Exists(smDir)) Directory.Delete(smDir, true); } catch { }
            try { Registry.CurrentUser.DeleteSubKeyTree(UninstRegPath, false); } catch { }
            if (Directory.Exists(installDir))
            {
                try
                {
                    ProcessStartInfo psi = new ProcessStartInfo("cmd.exe",
                        "/c ping 127.0.0.1 -n 2 >nul & rmdir /s /q \"" + installDir + "\"");
                    psi.CreateNoWindow = true;
                    psi.UseShellExecute = false;
                    Process.Start(psi);
                }
                catch { }
            }
            if (!silent)
                MessageBox.Show(AppName + " 已卸载（产线历史台账已保留）。", AppName, MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
    }

    class SetupForm : Form
    {
        private TextBox txtDir;
        private CheckBox chkDesk, chkSm, chkLaunch;
        private ProgressBar bar;
        private Label lblStatus;
        private Button btnInstall, btnClose;
        private bool installing;

        public SetupForm()
        {
            Text = FactoryInstallerCore.AppName + " 安装向导";
            ClientSize = new Size(520, 350);
            FormBorderStyle = FormBorderStyle.FixedDialog;
            MaximizeBox = false;
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = Color.FromArgb(237, 241, 245);
            Font = new Font("Microsoft YaHei UI", 9.5f);
            try { Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath); } catch { }

            Panel banner = new Panel { Location = new Point(0, 0), Size = new Size(520, 82), BackColor = Color.FromArgb(15, 43, 78) };
            banner.Controls.Add(new Label { Text = "凯上调试盒产线烧录工具 v1.0", ForeColor = Color.White, Font = new Font("Microsoft YaHei UI", 15f, FontStyle.Bold), AutoSize = true, Location = new Point(22, 16) });
            banner.Controls.Add(new Label { Text = "单台烧录 · 单机专属密钥签发 · 防重审计台账", ForeColor = Color.FromArgb(191, 212, 240), Font = new Font("Microsoft YaHei UI", 9f), AutoSize = true, Location = new Point(24, 49) });
            Controls.Add(banner);

            Controls.Add(new Label { Text = "安装目录（仅限内部产线工位使用）：", Location = new Point(24, 102), AutoSize = true });
            txtDir = new TextBox { Location = new Point(24, 126), Size = new Size(382, 26), Text = FactoryInstallerCore.DefaultInstallDir };
            Controls.Add(txtDir);

            Button btnBrowse = new Button { Text = "浏览...", Location = new Point(414, 125), Size = new Size(82, 27) };
            btnBrowse.Click += delegate
            {
                using (FolderBrowserDialog fbd = new FolderBrowserDialog { SelectedPath = txtDir.Text })
                    if (fbd.ShowDialog(this) == DialogResult.OK) txtDir.Text = fbd.SelectedPath;
            };
            Controls.Add(btnBrowse);

            chkDesk = new CheckBox { Text = "创建桌面快捷方式（凯上调试盒产线烧录工具）", Location = new Point(24, 166), AutoSize = true, Checked = true };
            chkSm = new CheckBox { Text = "创建开始菜单快捷方式与卸载入口", Location = new Point(24, 194), AutoSize = true, Checked = true };
            chkLaunch = new CheckBox { Text = "安装完成后立即启动", Location = new Point(24, 222), AutoSize = true, Checked = true };
            Controls.Add(chkDesk); Controls.Add(chkSm); Controls.Add(chkLaunch);

            bar = new ProgressBar { Location = new Point(24, 256), Size = new Size(472, 20), Minimum = 0, Maximum = 100 };
            Controls.Add(bar);
            lblStatus = new Label { Text = "准备就绪，点击“立即安装”。", Location = new Point(24, 282), Size = new Size(472, 20) };
            Controls.Add(lblStatus);

            btnInstall = new Button { Text = "立即安装", Location = new Point(296, 308), Size = new Size(106, 32), BackColor = Color.FromArgb(21, 128, 61), ForeColor = Color.White, FlatStyle = FlatStyle.Flat, Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold) };
            btnInstall.FlatAppearance.BorderSize = 0;
            btnInstall.Click += OnInstall;
            Controls.Add(btnInstall);

            btnClose = new Button { Text = "退出", Location = new Point(410, 308), Size = new Size(86, 32) };
            btnClose.Click += delegate { if (!installing) Close(); };
            Controls.Add(btnClose);
        }

        private void OnInstall(object sender, EventArgs e)
        {
            if (installing) return;
            installing = true;
            btnInstall.Enabled = false;
            string dir = txtDir.Text.Trim();
            bool desk = chkDesk.Checked, sm = chkSm.Checked, launch = chkLaunch.Checked;
            ThreadPool.QueueUserWorkItem(delegate
            {
                try
                {
                    FactoryInstallerCore.Install(dir, desk, sm, delegate(int pct, string msg)
                    {
                        BeginInvoke((Action)delegate { bar.Value = Math.Max(0, Math.Min(100, pct)); lblStatus.Text = msg; });
                    });
                    BeginInvoke((Action)delegate
                    {
                        installing = false;
                        if (launch)
                        {
                            try { Process.Start(new ProcessStartInfo(Path.Combine(dir, FactoryInstallerCore.ExeName)) { WorkingDirectory = dir, UseShellExecute = true }); } catch { }
                            Close();
                        }
                        else
                        {
                            btnClose.Text = "完成";
                        }
                    });
                }
                catch (Exception ex)
                {
                    BeginInvoke((Action)delegate
                    {
                        installing = false;
                        lblStatus.Text = "安装失败: " + ex.Message;
                        MessageBox.Show(this, "安装失败:\n" + ex.Message, FactoryInstallerCore.AppName, MessageBoxButtons.OK, MessageBoxIcon.Error);
                        btnInstall.Enabled = true;
                    });
                }
            });
        }
    }

    static class Program
    {
        [STAThread]
        static int Main(string[] args)
        {
            bool silent = false, uninstall = false, noLaunch = false;
            string customDir = null;
            for (int i = 0; i < args.Length; i++)
            {
                if (args[i].Equals("--silent", StringComparison.OrdinalIgnoreCase)) silent = true;
                else if (args[i].Equals("--uninstall", StringComparison.OrdinalIgnoreCase)) uninstall = true;
                else if (args[i].Equals("--no-launch", StringComparison.OrdinalIgnoreCase)) noLaunch = true;
                else if (args[i].Equals("--dir", StringComparison.OrdinalIgnoreCase) && i + 1 < args.Length) customDir = args[++i];
            }
            if (uninstall)
            {
                if (!silent && MessageBox.Show("确定要卸载“" + FactoryInstallerCore.AppName + "”吗？", FactoryInstallerCore.AppName, MessageBoxButtons.YesNo, MessageBoxIcon.Question) != DialogResult.Yes)
                    return 0;
                FactoryInstallerCore.Uninstall(silent);
                return 0;
            }
            if (silent)
            {
                string dir = string.IsNullOrWhiteSpace(customDir) ? FactoryInstallerCore.DefaultInstallDir : customDir;
                FactoryInstallerCore.Install(dir, true, true, delegate(int pct, string msg) { });
                if (!noLaunch)
                    Process.Start(new ProcessStartInfo(Path.Combine(dir, FactoryInstallerCore.ExeName)) { WorkingDirectory = dir, UseShellExecute = true });
                return 0;
            }
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new SetupForm());
            return 0;
        }
    }
}
