using System;using System.IO;using System.Linq;using System.Runtime.InteropServices;using System.Web.Script.Serialization;using System.Security.Cryptography;using SolidWorks.Interop.sldworks;
class ExportFin {
 static string Hash(string p){using(var f=new FileStream(p,FileMode.Open,FileAccess.Read,FileShare.ReadWrite))using(var h=SHA256.Create())return BitConverter.ToString(h.ComputeHash(f)).Replace("-","").ToLowerInvariant();}
 [STAThread] static int Main(string[] a){try{
  var sw=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));if(sw.GetProcessID()!=int.Parse(a[0]))throw new Exception("Wrong process");
  string path=Path.GetFullPath(a[1]),output=Path.GetFullPath(a[2]),hash=Hash(path);Directory.CreateDirectory(output);
  var docs=(object[])sw.GetDocuments();IModelDoc2 doc=docs.Cast<IModelDoc2>().FirstOrDefault(d=>string.Equals(d.GetPathName(),path,StringComparison.OrdinalIgnoreCase));
  bool opened=false;if(doc==null){int e=0,w=0;doc=(IModelDoc2)sw.OpenDoc6(path,1,3,"",ref e,ref w);if(doc==null||!doc.IsOpenedReadOnly())throw new Exception("Read-only open failed");opened=true;}
  bool dirty=doc.GetSaveFlag();var part=(IPartDoc)doc;float[] vertices=(float[])part.GetTessTriangles(true),normals=(float[])part.GetTessNorms();
  using(var writer=new BinaryWriter(File.Create(Path.Combine(output,"part.f32"))))foreach(float v in vertices)writer.Write(v);
  using(var writer=new BinaryWriter(File.Create(Path.Combine(output,"normals.f32"))))foreach(float v in normals)writer.Write(v);
  string after=Hash(path);if(hash!=after)throw new Exception("Source changed");
  File.WriteAllText(Path.Combine(output,"source.json"),new JavaScriptSerializer().Serialize(new{path=path,before=hash,after=after,triangles=vertices.Length/9,dirtyBefore=dirty,dirtyAfter=doc.GetSaveFlag(),openedReadOnly=opened,noSave=true,noRebuild=true}));
  Console.WriteLine("FIN "+doc.GetTitle()+" "+vertices.Length/9);return 0;
 }catch(Exception e){Console.Error.WriteLine(e);return 1;}}
}
