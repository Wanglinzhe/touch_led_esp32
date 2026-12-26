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

[assembly: AssemblyTitle("凯上调试盒上位机 安装程序")]
[assembly: AssemblyProduct("KS Photonics Studio")]
[assembly: AssemblyCompany("KS Photonics")]
[assembly: AssemblyVersion("1.0.0.0")]

namespace KsStudioInstaller
{
    static class InstallerCore
    {
        public const string AppKey = "KS_Photonics_Studio";
        public const string AppName = "凯上调试盒上位机";
        public const string AppVersion = "1.0.0";
        public const string ExeName = "KS_Studio.exe";
        public const string IconName = "ks_logo.ico";
        public const string ResourceName = "KS_STUDIO_PAYLOAD.zip";
        public const string SigResourceName = "KS_STUDIO_PAYLOAD.zip.sig";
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
                foreach (Process p in Process.GetProcessesByName("KS_Studio"))
                {
                    try { p.Kill(); p.WaitForExit(3000); } catch { }
                }
            }
            catch { }
        }

        public static void CreateShortcut(string lnkPath, string targetPath, string workingDir, string iconPath, string desc)
        {
            Type shellType = Type.GetTypeFromProgID("WScript.Shell");
            if (shellType == null) throw new InvalidOperationException("无法创建快捷方式组件 (WScript.Shell)");
            object shell = Activator.CreateInstance(shellType);
            object shortcut = shellType.InvokeMember("CreateShortcut", BindingFlags.InvokeMethod, null, shell, new object[] { lnkPath });
            Type scType = shortcut.GetType();
            scType.InvokeMember("TargetPath", BindingFlags.SetProperty, null, shortcut, new object[] { targetPath });
            scType.InvokeMember("WorkingDirectory", BindingFlags.SetProperty, null, shortcut, new object[] { workingDir });
            scType.InvokeMember("Description", BindingFlags.SetProperty, null, shortcut, new object[] { desc });
            if (!string.IsNullOrEmpty(iconPath) && File.Exists(iconPath))
            {
                scType.InvokeMember("IconLocation", BindingFlags.SetProperty, null, shortcut, new object[] { iconPath + ",0" });
            }
            else if (!string.IsNullOrEmpty(targetPath) && File.Exists(targetPath))
            {
                scType.InvokeMember("IconLocation", BindingFlags.SetProperty, null, shortcut, new object[] { targetPath + ",0" });
            }
            scType.InvokeMember("Save", BindingFlags.InvokeMethod, null, shortcut, null);
        }

        public static void Install(
            string installDir,
            bool makeDesktopShortcut,
            bool makeStartMenuShortcut,
            Action<int, string> progress)
        {
            if (string.IsNullOrWhiteSpace(installDir))
                throw new ArgumentException("安装路径不能为空");

            progress(5, "正在校验安装包签名...");
            Assembly asm = Assembly.GetExecutingAssembly();
            byte[] payloadBytes;
            byte[] sigBytes;
            using (Stream res = asm.GetManifestResourceStream(ResourceName))
            {
                if (res == null)
                    throw new InvalidOperationException("安装包内缺少资源: " + ResourceName);
                using (MemoryStream ms = new MemoryStream())
                {
                    res.CopyTo(ms);
                    payloadBytes = ms.ToArray();
                }
            }
            using (Stream sres = asm.GetManifestResourceStream(SigResourceName))
            {
                if (sres == null)
                    throw new InvalidOperationException("安装包缺少签名资源，已中止安装");
                using (MemoryStream ms = new MemoryStream())
                {
                    sres.CopyTo(ms);
                    sigBytes = ms.ToArray();
                }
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

            progress(8, "正在停止旧版本进程...");
            StopRunningApp();

            Directory.CreateDirectory(installDir);
            using (MemoryStream res = new MemoryStream(payloadBytes))
            {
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
                        int pct = 10 + (int)((idx * 70L) / total);
                        if ((idx % 10 == 0) || (idx == total))
                            progress(pct, "正在解压程序文件 (" + idx + "/" + total + ")...");
                    }
                }
            }

            progress(85, "正在写入卸载程序...");
            string selfExe = asm.Location;
            string uninstExe = Path.Combine(installDir, "Uninstall.exe");
            if (!string.Equals(Path.GetFullPath(selfExe), Path.GetFullPath(uninstExe), StringComparison.OrdinalIgnoreCase))
            {
                File.Copy(selfExe, uninstExe, true);
            }

            string targetExe = Path.Combine(installDir, ExeName);
            string iconPath = Path.Combine(installDir, IconName);

            if (makeDesktopShortcut)
            {
                progress(90, "正在创建桌面快捷方式...");
                string deskDir = Environment.GetFolderPath(Environment.SpecialFolder.DesktopDirectory);
                CreateShortcut(Path.Combine(deskDir, AppName + ".lnk"), targetExe, installDir, iconPath, AppName);
            }

            if (makeStartMenuShortcut)
            {
                progress(94, "正在创建开始菜单快捷方式...");
                string smDir = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.Programs), AppName);
                Directory.CreateDirectory(smDir);
                CreateShortcut(Path.Combine(smDir, AppName + ".lnk"), targetExe, installDir, iconPath, AppName);
                CreateShortcut(Path.Combine(smDir, "卸载" + AppName + ".lnk"), uninstExe, installDir, iconPath, "卸载" + AppName);
                using (RegistryKey rk = Registry.CurrentUser.CreateSubKey(UninstRegPath))
                {
                    rk.SetValue("StartMenuDir", smDir);
                }
            }

            progress(97, "正在注册系统卸载项...");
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

            try
            {
                string deskLnk = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.DesktopDirectory), AppName + ".lnk");
                if (File.Exists(deskLnk)) File.Delete(deskLnk);
            }
            catch { }

            try
            {
                if (Directory.Exists(smDir)) Directory.Delete(smDir, true);
            }
            catch { }

            try
            {
                Registry.CurrentUser.DeleteSubKeyTree(UninstRegPath, false);
            }
            catch { }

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
            {
                MessageBox.Show(AppName + " 已卸载完成。", AppName, MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
        }
    }

    class SetupForm : Form
    {
        private TextBox txtDir;
        private Button btnBrowse;
        private CheckBox chkDesktop;
        private CheckBox chkStartMenu;
        private CheckBox chkLaunch;
        private ProgressBar bar;
        private Label lblStatus;
        private Button btnInstall;
        private Button btnClose;
        private bool installing;

        public SetupForm()
        {
            Text = InstallerCore.AppName + " 安装向导";
            ClientSize = new Size(520, 356);
            FormBorderStyle = FormBorderStyle.FixedDialog;
            MaximizeBox = false;
            StartPosition = FormStartPosition.CenterScreen;
            BackColor = Color.FromArgb(244, 249, 216);
            Font = new Font("Microsoft YaHei UI", 9.5f);
            try { Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath); } catch { }

            Panel banner = new Panel
            {
                Location = new Point(0, 0),
                Size = new Size(520, 82),
                BackColor = Color.FromArgb(11, 59, 130)
            };
            Label lblTitle = new Label
            {
                Text = "凯上调试盒上位机 v1.0",
                ForeColor = Color.White,
                Font = new Font("Microsoft YaHei UI", 16f, FontStyle.Bold),
                AutoSize = true,
                Location = new Point(22, 16)
            };
            Label lblSub = new Label
            {
                Text = "凯上光电 · 光栅读数头实时调试与在线更新",
                ForeColor = Color.FromArgb(204, 224, 255),
                Font = new Font("Microsoft YaHei UI", 9f),
                AutoSize = true,
                Location = new Point(24, 49)
            };
            banner.Controls.Add(lblTitle);
            banner.Controls.Add(lblSub);
            Controls.Add(banner);

            Label lblDir = new Label
            {
                Text = "安装目录（无需管理员权限）：",
                Location = new Point(24, 102),
                AutoSize = true,
                ForeColor = Color.FromArgb(30, 42, 20)
            };
            Controls.Add(lblDir);

            txtDir = new TextBox
            {
                Location = new Point(24, 126),
                Size = new Size(382, 26),
                Text = InstallerCore.DefaultInstallDir
            };
            Controls.Add(txtDir);

            btnBrowse = new Button
            {
                Text = "浏览...",
                Location = new Point(414, 125),
                Size = new Size(82, 27)
            };
            btnBrowse.Click += delegate
            {
                using (FolderBrowserDialog fbd = new FolderBrowserDialog())
                {
                    fbd.SelectedPath = txtDir.Text;
                    fbd.Description = "选择安装目录";
                    if (fbd.ShowDialog(this) == DialogResult.OK)
                    {
                        string chosen = fbd.SelectedPath;
                        if (!chosen.EndsWith(InstallerCore.AppKey, StringComparison.OrdinalIgnoreCase))
                            chosen = Path.Combine(chosen, InstallerCore.AppKey);
                        txtDir.Text = chosen;
                    }
                }
            };
            Controls.Add(btnBrowse);

            chkDesktop = new CheckBox
            {
                Text = "创建桌面快捷方式（凯上调试盒上位机）",
                Location = new Point(24, 168),
                AutoSize = true,
                Checked = true
            };
            chkStartMenu = new CheckBox
            {
                Text = "创建开始菜单快捷方式与卸载入口",
                Location = new Point(24, 196),
                AutoSize = true,
                Checked = true
            };
            chkLaunch = new CheckBox
            {
                Text = "安装完成后立即启动上位机",
                Location = new Point(24, 224),
                AutoSize = true,
                Checked = true
            };
            Controls.Add(chkDesktop);
            Controls.Add(chkStartMenu);
            Controls.Add(chkLaunch);

            bar = new ProgressBar
            {
                Location = new Point(24, 260),
                Size = new Size(472, 20),
                Minimum = 0,
                Maximum = 100
            };
            Controls.Add(bar);

            lblStatus = new Label
            {
                Text = "准备就绪，点击“立即安装”开始。",
                Location = new Point(24, 286),
                Size = new Size(472, 20),
                ForeColor = Color.FromArgb(43, 51, 28)
            };
            Controls.Add(lblStatus);

            btnInstall = new Button
            {
                Text = "立即安装",
                Location = new Point(296, 312),
                Size = new Size(106, 32),
                BackColor = Color.FromArgb(22, 138, 78),
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat,
                Font = new Font("Microsoft YaHei UI", 9.5f, FontStyle.Bold)
            };
            btnInstall.FlatAppearance.BorderSize = 0;
            btnInstall.Click += OnInstallClick;
            Controls.Add(btnInstall);

            btnClose = new Button
            {
                Text = "退出",
                Location = new Point(410, 312),
                Size = new Size(86, 32)
            };
            btnClose.Click += delegate { if (!installing) Close(); };
            Controls.Add(btnClose);
        }

        private void OnInstallClick(object sender, EventArgs e)
        {
            if (installing) return;
            installing = true;
            btnInstall.Enabled = false;
            btnBrowse.Enabled = false;
            txtDir.Enabled = false;
            chkDesktop.Enabled = false;
            chkStartMenu.Enabled = false;
            chkLaunch.Enabled = false;
            btnClose.Enabled = false;

            string dir = txtDir.Text.Trim();
            bool desk = chkDesktop.Checked;
            bool sm = chkStartMenu.Checked;
            bool launch = chkLaunch.Checked;

            ThreadPool.QueueUserWorkItem(delegate
            {
                try
                {
                    InstallerCore.Install(dir, desk, sm, delegate(int pct, string msg)
                    {
                        BeginInvoke((Action)delegate
                        {
                            bar.Value = Math.Max(0, Math.Min(100, pct));
                            lblStatus.Text = msg;
                        });
                    });
                    BeginInvoke((Action)delegate
                    {
                        installing = false;
                        if (launch)
                        {
                            try
                            {
                                string exe = Path.Combine(dir, InstallerCore.ExeName);
                                Process.Start(new ProcessStartInfo(exe) { WorkingDirectory = dir, UseShellExecute = true });
                            }
                            catch { }
                            Close();
                        }
                        else
                        {
                            MessageBox.Show(this, "安装成功！\n已创建桌面快捷方式“凯上调试盒上位机”。", InstallerCore.AppName,
                                MessageBoxButtons.OK, MessageBoxIcon.Information);
                            btnClose.Enabled = true;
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
                        MessageBox.Show(this, "安装失败:\n" + ex.Message, InstallerCore.AppName,
                            MessageBoxButtons.OK, MessageBoxIcon.Error);
                        btnInstall.Enabled = true;
                        btnBrowse.Enabled = true;
                        txtDir.Enabled = true;
                        chkDesktop.Enabled = true;
                        chkStartMenu.Enabled = true;
                        chkLaunch.Enabled = true;
                        btnClose.Enabled = true;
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
            bool silent = false;
            bool uninstall = false;
            bool noLaunch = false;
            string customDir = null;

            for (int i = 0; i < args.Length; i++)
            {
                string a = args[i];
                if (a.Equals("--silent", StringComparison.OrdinalIgnoreCase)) silent = true;
                else if (a.Equals("--uninstall", StringComparison.OrdinalIgnoreCase)) uninstall = true;
                else if (a.Equals("--no-launch", StringComparison.OrdinalIgnoreCase)) noLaunch = true;
                else if (a.Equals("--dir", StringComparison.OrdinalIgnoreCase) && i + 1 < args.Length) customDir = args[++i];
            }

            if (uninstall)
            {
                if (!silent)
                {
                    DialogResult r = MessageBox.Show(
                        "确定要卸载“" + InstallerCore.AppName + "”吗？",
                        InstallerCore.AppName, MessageBoxButtons.YesNo, MessageBoxIcon.Question);
                    if (r != DialogResult.Yes) return 0;
                }
                InstallerCore.Uninstall(silent);
                return 0;
            }

            if (silent)
            {
                string dir = string.IsNullOrWhiteSpace(customDir) ? InstallerCore.DefaultInstallDir : customDir;
                InstallerCore.Install(dir, true, true, delegate(int pct, string msg) { });
                if (!noLaunch)
                {
                    string exe = Path.Combine(dir, InstallerCore.ExeName);
                    Process.Start(new ProcessStartInfo(exe) { WorkingDirectory = dir, UseShellExecute = true });
                }
                return 0;
            }

            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new SetupForm());
            return 0;
        }
    }
}
