package com.ionores.spp;

import java.io.*;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.*;

/** Immutable, content-addressed inputs owned by one research session. */
final class SessionProductArchive {
    static final class Entry {
        final String sha256, originalPath, relativePath;
        final File file;
        final long bytes, firstUseUtcMs, committedMtime;
        final int firstGpsWeek;
        final double firstGpsTow;
        Entry(String hash, File source, File archived, long utc, int week, double tow) {
            sha256=hash;originalPath=source.getAbsolutePath();file=archived;
            relativePath="products/"+archived.getName();bytes=archived.length();
            firstUseUtcMs=utc;firstGpsWeek=week;firstGpsTow=tow;committedMtime=archived.lastModified();
        }
    }
    private final File directory;
    private final boolean cppCore;
    private final Map<String,Entry> entries=new LinkedHashMap<>();
    SessionProductArchive(File sessionDirectory) { this(sessionDirectory, false); }
    SessionProductArchive(File sessionDirectory, boolean cppCore) {
        directory = new File(sessionDirectory, "products");
        this.cppCore = cppCore;
    }
    synchronized List<Entry> entries(){return new ArrayList<>(entries.values());}
    private static native void commitProductNative(byte[] source, byte[] target, byte[] staging,
                                                   String expectedHash) throws IOException;
    synchronized Entry archive(String path,String expectedHash,long utc,int week,double tow) throws IOException {
        boolean validHash = cppCore ? IonoSppNative.rtGimValidArchiveHash(expectedHash)
                : expectedHash != null && expectedHash.matches("[0-9a-f]{64}");
        if (!validHash) throw new IOException("Product SHA256 unavailable");
        Entry old=entries.get(expectedHash);
        if (old != null) {
            boolean regularFile = old.file.isFile();
            long bytes = regularFile ? old.file.length() : -1L;
            long modified = regularFile ? old.file.lastModified() : -1L;
            if (cppCore ? IonoSppNative.rtGimReuseArchive(regularFile, bytes, modified,
                    old.bytes, old.committedMtime)
                    : regularFile && bytes == old.bytes && modified == old.committedMtime) return old;
        }
        if(!directory.isDirectory()&&!directory.mkdirs())throw new IOException("Cannot create session products directory");
        File source=new File(path),target=new File(directory,expectedHash+".ionex");
        File temporary=File.createTempFile("product-",".tmp",directory);
        try {
            if (cppCore) {
                commitProductNative(RotiBatchRunner.utf8(source.getAbsolutePath()),
                        RotiBatchRunner.utf8(target.getAbsolutePath()),
                        RotiBatchRunner.utf8(temporary.getAbsolutePath()), expectedHash);
            } else {
            MessageDigest hash=digest();
            try(InputStream in=new BufferedInputStream(new FileInputStream(source));
                FileOutputStream out=new FileOutputStream(temporary)) {
                byte[] buffer=new byte[32768];int n;
                while((n=in.read(buffer))!=-1){out.write(buffer,0,n);hash.update(buffer,0,n);}
                out.getFD().sync();
            }
            if(!hex(hash.digest()).equals(expectedHash))throw new IOException("Product changed while archiving");
            // A previously committed identical file may survive a logger restart.
            if(target.isFile()&&sha256(target).equals(expectedHash)) {
                if(!temporary.delete())throw new IOException("Cannot remove product staging file");
            } else {
                if(target.exists()&&!target.delete())throw new IOException("Cannot replace corrupt product archive");
                if(!temporary.renameTo(target))throw new IOException("Cannot commit product archive");
            }
            }
            Entry result=new Entry(expectedHash,old==null?source:new File(old.originalPath),target,
                    old==null?utc:old.firstUseUtcMs,old==null?week:old.firstGpsWeek,old==null?tow:old.firstGpsTow);
            entries.put(expectedHash,result);return result;
        } finally {if(temporary.exists())temporary.delete();}
    }
    static String sha256(File file)throws IOException{
        MessageDigest hash=digest();
        try(InputStream in=new BufferedInputStream(new FileInputStream(file))){byte[] b=new byte[32768];int n;while((n=in.read(b))!=-1)hash.update(b,0,n);}
        return hex(hash.digest());
    }
    private static MessageDigest digest(){try{return MessageDigest.getInstance("SHA-256");}catch(NoSuchAlgorithmException e){throw new AssertionError(e);}}
    private static String hex(byte[] bytes){StringBuilder s=new StringBuilder();for(byte b:bytes)s.append(String.format(Locale.ROOT,"%02x",b&255));return s.toString();}
}
