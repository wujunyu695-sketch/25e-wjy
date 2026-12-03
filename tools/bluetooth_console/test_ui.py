"""创建真实Tk控件但不连接串口，检查双模式界面和编辑器生命周期。"""
import tkinter as tk
import unittest
from unittest.mock import patch
from app import App

class ModeUITests(unittest.TestCase):
    def test_pages_and_weighted_editor(self):
        root=tk.Tk()
        root.withdraw()
        errors=[]
        root.report_callback_exception=lambda *args:errors.append(args)
        try:
            with patch.object(App,'refresh_ports'), patch.object(App,'load_settings'), patch('track_ui.TrackPanel.load'):
                app=App(root,demo=True)
            root.update()
            self.assertEqual(len(app.mode_tabs.tabs()),2)
            app.demo_tick()
            self.assertEqual(len(app.track_panel.table.get_children()),3)
            self.assertIn(30,app.track_panel.fields)
            app.track_panel.open_editor()
            root.update_idletasks()
            self.assertTrue(app.track_panel.editor.winfo_exists())
            app.track_panel.editor.destroy()
            app.mode_tabs.select(1)
            root.update()
            self.assertEqual(app.operating_mode,'APP')
            self.assertEqual(app.manual_row.winfo_manager(),'')
            app.mode_tabs.select(0)
            root.update()
            self.assertEqual(app.operating_mode,'DEBUG')
            self.assertEqual(app.manual_row.winfo_manager(),'pack')
            self.assertEqual(errors,[])
        finally:
            for timer in root.tk.call('after','info'):root.after_cancel(timer)
            root.destroy()

if __name__=='__main__':unittest.main()
