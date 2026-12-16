package com.ionores.spp;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;

/** Optional v1 companion. SHA-256 binds both the original OBS and exact metadata bytes. */
public final class ObservationMetadata {
    private ObservationMetadata(){}
    private static String digest(File file,long length)throws Exception {
        MessageDigest d=MessageDigest.getInstance("SHA-256");
        try(InputStream in=new FileInputStream(file)){
            byte[] b=new byte[65536];long left=length;int n;
            while(left>0&&(n=in.read(b,0,(int)Math.min(left,b.length)))>0){d.update(b,0,n);left-=n;}
            if(left!=0)throw new IOException("Truncated metadata");
        }
        StringBuilder s=new StringBuilder();for(byte b:d.digest())s.append(String.format(java.util.Locale.US,"%02x",b&255));return s.toString();
    }
    public static void seal(String observation) throws IOException {
        seal(observation, false);
    }

    static void sealForApp(String observation) throws IOException {
        seal(observation, BuildConfig.CPP_CORE);
    }

    private static native byte[] buildSealNative(byte[] observation, byte[] metadata, long metadataLength) throws IOException;

    private static void seal(String observation, boolean cppCore) throws IOException {
        File obs=new File(observation),meta=new File(observation+".if12meta");
        if(!meta.isFile())return;
        try {
            long length = meta.length();
            byte[] footer;
            if (cppCore) {
                footer = buildSealNative(utf8Path(obs), utf8Path(meta), length);
            } else {
                String obsHash = digest(obs, obs.length()), metaHash = digest(meta, length);
                footer = ("#SHA256 " + length + " " + obsHash + " " + metaHash + "\n")
                        .getBytes(StandardCharsets.US_ASCII);
            }
            try (FileOutputStream out = new FileOutputStream(meta, true)) {
                out.write(footer);
            }
        }catch(Exception e){throw new IOException("Metadata seal failed",e);}
    }
    public static String verifiedCompanion(String observation) {
        return verifiedCompanion(observation, false);
    }
    static String verifiedCompanionForApp(String observation) {
        return verifiedCompanion(observation, BuildConfig.CPP_CORE);
    }
    private static native void verifySealNative(byte[] observation, byte[] metadata) throws IOException;

    private static byte[] utf8Path(File file) {
        return file.getAbsolutePath().getBytes(StandardCharsets.UTF_8);
    }
    private static String verifiedCompanion(String observation, boolean cppCore) {
        if(observation==null)return null;
        File obs=new File(observation),meta=new File(observation+".if12meta");if(!meta.isFile())return null;
        if (cppCore) {
            try {
                verifySealNative(utf8Path(obs), utf8Path(meta));
                return meta.getAbsolutePath();
            } catch (IOException error) {
                throw new IllegalArgumentException("Companion metadata identity verification failed: "+error.getMessage(),error);
            }
        }
        try(RandomAccessFile f=new RandomAccessFile(meta,"r")){
            long start=Math.max(0,f.length()-256);f.seek(start);byte[] tail=new byte[(int)(f.length()-start)];f.readFully(tail);
            String s=new String(tail,StandardCharsets.US_ASCII);int pos=s.lastIndexOf("#SHA256 ");
            if(pos<0)throw new IOException("Unsealed companion");
            String[] fields=s.substring(pos).trim().split("\\s+");
            if(fields.length!=4)throw new IOException("Invalid seal");
            long bytes=Long.parseLong(fields[1]);
            if(bytes!=start+pos||!fields[2].equals(digest(obs,obs.length()))||!fields[3].equals(digest(meta,bytes)))
                throw new IOException("OBS or metadata SHA-256 mismatch");
            return meta.getAbsolutePath();
        }catch(Exception e){throw new IllegalArgumentException("Companion metadata identity verification failed: "+e.getMessage(),e);}
    }
    /** Used after the user selects a companion separately from an OBS file. */
    public static void attach(File selected,String observation)throws IOException {
        attach(selected, observation, false);
    }
    static void attachForApp(File selected, String observation) throws IOException {
        attach(selected, observation, BuildConfig.CPP_CORE);
    }
    private static void attach(File selected, String observation, boolean cppCore) throws IOException {
        File destination=new File(observation+".if12meta");
        if(selected.getCanonicalFile().equals(destination.getCanonicalFile())){verifiedCompanion(observation,cppCore);return;}
        File previous=new File(destination+".previous");boolean had=destination.isFile();
        if(had&&!destination.renameTo(previous))throw new IOException("Cannot preserve previous companion");
        try {
            try(InputStream in=new FileInputStream(selected);OutputStream out=new FileOutputStream(destination)){
                byte[] b=new byte[65536];int n;while((n=in.read(b))>=0)out.write(b,0,n);
            }
            verifiedCompanion(observation,cppCore);
            if(had&&!previous.delete())previous.deleteOnExit();
        }catch(Exception e){destination.delete();if(had)previous.renameTo(destination);throw new IOException(e);}
    }
}
